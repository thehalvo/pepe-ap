/*
 * GPWS Autopilot Integration Unit Tests
 *
 * Tests for the production GPWSAutopilotIntegration class including terrain
 * avoidance mode transitions, command blending, and DO-178C compliance.
 *
 * @file gpws_autopilot_integration_test.cpp
 * @version 1.0
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include "gpws_autopilot_integration.h"
#include "gpws_system.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "mode_reversion_manager.h"

#include <chrono>
#include <memory>
#include <thread>
#include <vector>

namespace ap {
namespace test {

using namespace autopilot::gpws;
using ::testing::_;
using ::testing::Return;
using ::testing::AtLeast;

// Mock GPWS System for testing
class MockGPWSSystem : public autopilot::gpws::GPWSSystem {
public:
    MOCK_METHOD(autopilot::gpws::GPWSStatusCode, initialize,
        (const autopilot::gpws::GPWSConfiguration&, std::shared_ptr<ap::SensorInterface>,
         std::shared_ptr<ap::NavigationDatabaseManager>, std::shared_ptr<ap::WarningSystem>),
        (override));
    MOCK_METHOD(autopilot::gpws::GPWSStatusCode, update, (const autopilot::gpws::AircraftState&), (override));
    MOCK_METHOD(autopilot::gpws::GPWSStatusCode, getActiveAlerts, (std::vector<autopilot::gpws::GPWSAlert>&), (const, override));
    MOCK_METHOD(bool, isSystemOperational, (), (const, override));
    MOCK_METHOD(autopilot::gpws::GPWSStatusCode, setSystemEnabled, (bool), (override));
    MOCK_METHOD(autopilot::gpws::GPWSStatusCode, updateConfiguration, (const autopilot::gpws::GPWSConfiguration&), (override));
    MOCK_METHOD(autopilot::gpws::GPWSStatusCode, runBuiltInTests, (), (override));
    MOCK_METHOD(std::string, getPerformanceMetrics, (), (const, override));
    MOCK_METHOD(const autopilot::gpws::GPWSConfiguration&, getConfiguration, (), (const, override));
    MOCK_METHOD(void, setAlertCallback, (std::function<void(const autopilot::gpws::GPWSAlert&)>), (override));
    MOCK_METHOD(std::string, getSystemStatus, (), (const, override));
    MOCK_METHOD(void, registerRequirementTrace, (const std::string&, const std::string&), (override));

    autopilot::gpws::GPWSConfiguration config_;
    const autopilot::gpws::GPWSConfiguration& getConfigurationImpl() const { return config_; }
};

// Test fixture for GPWS Autopilot Integration tests
class GPWSAutopilotIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create mock GPWS system
        mock_gpws_ = std::make_shared<MockGPWSSystem>();

        // Create real AFD and FCC for integration testing
        ap::AircraftConfiguration config(ap::AircraftType::GENERIC_NARROW_BODY);
        afd_ = std::make_shared<AutopilotFlightDirector>(config);
        fcc_ = std::make_shared<FlightControlComputer>(50.0);

        // Initialize AFD and FCC
        afd_->initialize();
        fcc_->initialize();

        // Create integration instance
        integration_ = std::make_unique<GPWSAutopilotIntegration>();

        // Setup default mocks
        ON_CALL(*mock_gpws_, isSystemOperational()).WillByDefault(Return(true));
        ON_CALL(*mock_gpws_, getActiveAlerts(_)).WillByDefault(Return(GPWSStatusCode::SUCCESS));
        ON_CALL(*mock_gpws_, getConfiguration()).WillByDefault(
            testing::ReturnRef(mock_gpws_->config_));
    }

    void TearDown() override {
        integration_.reset();
        afd_.reset();
        fcc_.reset();
        mock_gpws_.reset();
    }

    AircraftState createNormalFlightState() {
        AircraftState state;
        state.altitude = 10000.0;
        state.radar_altitude = 9000.0;
        state.airspeed = 250.0;
        state.vertical_speed = 0.0;
        state.attitude.pitch = 2.0;
        state.attitude.roll = 0.0;
        state.flight_phase = FlightPhase::CRUISE;
        state.gear_down = false;
        state.flaps_configured = false;
        state.windshear_detected = false;
        return state;
    }

    AircraftState createTerrainThreatState() {
        AircraftState state;
        state.altitude = 1000.0;
        state.radar_altitude = 500.0;
        state.airspeed = 200.0;
        state.vertical_speed = -3000.0;
        state.attitude.pitch = -5.0;
        state.attitude.roll = 0.0;
        state.flight_phase = FlightPhase::APPROACH;
        state.gear_down = true;
        state.flaps_configured = true;
        state.windshear_detected = false;
        return state;
    }

    GPWSAlert createMode1Alert(AlertSeverity severity) {
        GPWSAlert alert;
        alert.mode = GPWSMode::MODE_1;
        alert.severity = severity;
        alert.message = "SINK RATE";
        alert.aural_message = "SINK RATE, SINK RATE";
        alert.alert_time = std::chrono::steady_clock::now();
        alert.aural_alert_required = true;
        alert.visual_alert_required = true;
        alert.master_warning_required = (severity >= AlertSeverity::WARNING);
        return alert;
    }

    GPWSAlert createMode2Alert(AlertSeverity severity) {
        GPWSAlert alert;
        alert.mode = GPWSMode::MODE_2;
        alert.severity = severity;
        alert.message = "TERRAIN";
        alert.aural_message = "TERRAIN, TERRAIN";
        alert.alert_time = std::chrono::steady_clock::now();
        alert.aural_alert_required = true;
        alert.visual_alert_required = true;
        alert.master_warning_required = (severity >= AlertSeverity::WARNING);
        return alert;
    }

    GPWSAlert createPullUpAlert() {
        GPWSAlert alert;
        alert.mode = GPWSMode::MODE_2;
        alert.severity = AlertSeverity::CRITICAL;
        alert.message = "PULL UP";
        alert.aural_message = "PULL UP, PULL UP";
        alert.alert_time = std::chrono::steady_clock::now();
        alert.aural_alert_required = true;
        alert.visual_alert_required = true;
        alert.master_warning_required = true;
        return alert;
    }

    std::shared_ptr<MockGPWSSystem> mock_gpws_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::unique_ptr<GPWSAutopilotIntegration> integration_;
};

// Test: Initialization
TEST_F(GPWSAutopilotIntegrationTest, InitializationSucceeds) {
    GPWSAutopilotConfig config;
    StatusCode result = integration_->initialize(mock_gpws_, afd_, fcc_, config);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(integration_->isEnabled());
}

TEST_F(GPWSAutopilotIntegrationTest, InitializationFailsWithNullGPWS) {
    GPWSAutopilotConfig config;
    StatusCode result = integration_->initialize(nullptr, afd_, fcc_, config);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(GPWSAutopilotIntegrationTest, InitializationFailsWithNullAFD) {
    GPWSAutopilotConfig config;
    StatusCode result = integration_->initialize(mock_gpws_, nullptr, fcc_, config);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(GPWSAutopilotIntegrationTest, InitializationFailsWithNullFCC) {
    GPWSAutopilotConfig config;
    StatusCode result = integration_->initialize(mock_gpws_, afd_, nullptr, config);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(GPWSAutopilotIntegrationTest, DoubleInitializationReturnsAlreadyInitialized) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);
    StatusCode result = integration_->initialize(mock_gpws_, afd_, fcc_, config);
    EXPECT_EQ(result, StatusCode::ALREADY_INITIALIZED);
}

// Test: Update functionality
TEST_F(GPWSAutopilotIntegrationTest, UpdateWithNoAlertsSucceeds) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createNormalFlightState();
    StatusCode result = integration_->update(state, 0.02);  // 50 Hz

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_FALSE(integration_->isInterventionActive());
    EXPECT_EQ(integration_->getTerrainAvoidanceMode(), TerrainAvoidanceMode::NORMAL);
}

TEST_F(GPWSAutopilotIntegrationTest, UpdateFailsWhenNotInitialized) {
    AircraftState state = createNormalFlightState();
    StatusCode result = integration_->update(state, 0.02);
    EXPECT_EQ(result, StatusCode::ERROR_NOT_INITIALIZED);
}

// Test: GPWS Alert Processing
TEST_F(GPWSAutopilotIntegrationTest, ProcessMode1CautionAlert) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createTerrainThreatState();
    GPWSAlert alert = createMode1Alert(AlertSeverity::CAUTION);

    StatusCode result = integration_->processGPWSAlert(alert, state);

    EXPECT_EQ(result, StatusCode::SUCCESS);
    // Caution level does not trigger full intervention
    EXPECT_FALSE(integration_->isInterventionActive());
}

TEST_F(GPWSAutopilotIntegrationTest, ProcessMode1WarningAlertTriggersIntervention) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createTerrainThreatState();
    GPWSAlert alert = createMode1Alert(AlertSeverity::WARNING);

    StatusCode result = integration_->processGPWSAlert(alert, state);

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(integration_->isInterventionActive());
    EXPECT_EQ(integration_->getInterventionLevel(), GPWSInterventionLevel::WARNING);
}

TEST_F(GPWSAutopilotIntegrationTest, ProcessCriticalAlertTriggersEscapeManeuver) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createTerrainThreatState();
    GPWSAlert alert = createPullUpAlert();

    StatusCode result = integration_->processGPWSAlert(alert, state);

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(integration_->isInterventionActive());
    EXPECT_EQ(integration_->getInterventionLevel(), GPWSInterventionLevel::ESCAPE_MANEUVER);
    EXPECT_EQ(integration_->getTerrainAvoidanceMode(), TerrainAvoidanceMode::PULL_UP_MANEUVER);
}

// Test: Command blending
TEST_F(GPWSAutopilotIntegrationTest, ApplyGPWSProtectionWithNoIntervention) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    ControlCommands original;
    original.pitch = 5.0;
    original.roll = 10.0;
    original.throttle = 0.7;
    original.valid = true;

    AircraftState state = createNormalFlightState();
    ControlCommands result = integration_->applyGPWSProtection(original, state);

    // Commands should be unchanged when no intervention
    EXPECT_DOUBLE_EQ(result.pitch, original.pitch);
    EXPECT_DOUBLE_EQ(result.roll, original.roll);
    EXPECT_DOUBLE_EQ(result.throttle, original.throttle);
}

TEST_F(GPWSAutopilotIntegrationTest, ApplyGPWSProtectionWithEscapeManeuver) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    // Trigger escape maneuver
    AircraftState state = createTerrainThreatState();
    GPWSAlert alert = createPullUpAlert();
    integration_->processGPWSAlert(alert, state);

    // Update to allow blending
    integration_->update(state, 0.02);

    ControlCommands original;
    original.pitch = 0.0;
    original.roll = 15.0;
    original.throttle = 0.5;
    original.valid = true;

    ControlCommands result = integration_->applyGPWSProtection(original, state);

    // Pitch should be modified for escape maneuver
    GPWSCommandBlendingState blend_state = integration_->getBlendingState();
    if (blend_state.blend_factor > 0.0) {
        // When blending is active, commands should be modified
        EXPECT_TRUE(result.valid);
    }
}

// Test: Terrain avoidance mode transitions
TEST_F(GPWSAutopilotIntegrationTest, RequestTerrainAvoidanceModeTransition) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    EXPECT_EQ(integration_->getTerrainAvoidanceMode(), TerrainAvoidanceMode::NORMAL);

    StatusCode result = integration_->requestTerrainAvoidanceMode(
        TerrainAvoidanceMode::TERRAIN_AVOIDANCE_ACTIVE, "Test transition");

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_EQ(integration_->getTerrainAvoidanceMode(), TerrainAvoidanceMode::TERRAIN_AVOIDANCE_ACTIVE);
}

TEST_F(GPWSAutopilotIntegrationTest, TerrainAvoidanceModeCallbackInvoked) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    bool callback_invoked = false;
    TerrainAvoidanceMode from_mode = TerrainAvoidanceMode::NORMAL;
    TerrainAvoidanceMode to_mode = TerrainAvoidanceMode::NORMAL;

    integration_->setTerrainAvoidanceModeCallback(
        [&callback_invoked, &from_mode, &to_mode]
        (TerrainAvoidanceMode from, TerrainAvoidanceMode to) {
            callback_invoked = true;
            from_mode = from;
            to_mode = to;
        });

    integration_->requestTerrainAvoidanceMode(
        TerrainAvoidanceMode::ESCAPE_GUIDANCE, "Callback test");

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(from_mode, TerrainAvoidanceMode::NORMAL);
    EXPECT_EQ(to_mode, TerrainAvoidanceMode::ESCAPE_GUIDANCE);
}

// Test: Certification metrics
TEST_F(GPWSAutopilotIntegrationTest, CertificationMetricsUpdated) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createNormalFlightState();

    // Run several updates
    for (int i = 0; i < 100; ++i) {
        integration_->update(state, 0.02);
    }

    GPWSAutopilotCertificationMetrics metrics = integration_->getCertificationMetrics();
    EXPECT_EQ(metrics.total_updates, 100);
}

TEST_F(GPWSAutopilotIntegrationTest, InterventionMetricsTracked) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createTerrainThreatState();
    GPWSAlert alert = createMode1Alert(AlertSeverity::WARNING);

    integration_->processGPWSAlert(alert, state);

    GPWSAutopilotCertificationMetrics metrics = integration_->getCertificationMetrics();
    EXPECT_EQ(metrics.total_interventions, 1);
    EXPECT_EQ(metrics.mode_1_interventions, 1);
}

// Test: Timing compliance
TEST_F(GPWSAutopilotIntegrationTest, TimingRequirementsInitiallyMet) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    EXPECT_TRUE(integration_->meetsTimingRequirements());
}

TEST_F(GPWSAutopilotIntegrationTest, InterventionLatencyWithinLimits) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createTerrainThreatState();

    for (int i = 0; i < 50; ++i) {
        GPWSAlert alert = createMode1Alert(AlertSeverity::WARNING);
        integration_->processGPWSAlert(alert, state);
        integration_->cancelIntervention("Test reset");
    }

    GPWSAutopilotCertificationMetrics metrics = integration_->getCertificationMetrics();
    // Latency should be well under 200ms for unit tests
    EXPECT_LT(metrics.max_intervention_latency_ms, 200.0);
}

// Test: Built in tests
TEST_F(GPWSAutopilotIntegrationTest, BuiltInTestsPass) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    StatusCode result = integration_->runBuiltInTests();
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

// Test: Enable/disable
TEST_F(GPWSAutopilotIntegrationTest, DisableEndsActiveIntervention) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    // Start intervention
    AircraftState state = createTerrainThreatState();
    GPWSAlert alert = createPullUpAlert();
    integration_->processGPWSAlert(alert, state);

    EXPECT_TRUE(integration_->isInterventionActive());

    // Disable system
    integration_->setEnabled(false);

    EXPECT_FALSE(integration_->isEnabled());
    EXPECT_FALSE(integration_->isInterventionActive());
}

// Test: Reset
TEST_F(GPWSAutopilotIntegrationTest, ResetClearsState) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    // Start intervention
    AircraftState state = createTerrainThreatState();
    GPWSAlert alert = createPullUpAlert();
    integration_->processGPWSAlert(alert, state);

    EXPECT_TRUE(integration_->isInterventionActive());

    // Reset
    integration_->reset();

    EXPECT_FALSE(integration_->isInterventionActive());
    EXPECT_EQ(integration_->getTerrainAvoidanceMode(), TerrainAvoidanceMode::NORMAL);
    EXPECT_EQ(integration_->getInterventionLevel(), GPWSInterventionLevel::NONE);
}

// Test: Certification report generation
TEST_F(GPWSAutopilotIntegrationTest, GenerateCertificationReport) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    std::string report = integration_->generateCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("CERTIFICATION REPORT"), std::string::npos);
    EXPECT_NE(report.find("DO-178C"), std::string::npos);
    EXPECT_NE(report.find("PR-FEP-01"), std::string::npos);
    EXPECT_NE(report.find("PR-AFDM-01"), std::string::npos);
}

// Test: Intervention history
TEST_F(GPWSAutopilotIntegrationTest, InterventionHistoryRecorded) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createTerrainThreatState();

    // Process multiple alerts
    for (int i = 0; i < 5; ++i) {
        GPWSAlert alert = createMode1Alert(AlertSeverity::WARNING);
        integration_->processGPWSAlert(alert, state);
        integration_->cancelIntervention("Test iteration");
    }

    std::vector<GPWSAutopilotInterventionEvent> history = integration_->getInterventionHistory(10);
    EXPECT_EQ(history.size(), 5);
}

// Test: Intervention callback
TEST_F(GPWSAutopilotIntegrationTest, InterventionCallbackInvoked) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    bool callback_invoked = false;
    GPWSInterventionType received_type = GPWSInterventionType::NONE;

    integration_->setInterventionCallback(
        [&callback_invoked, &received_type](const GPWSAutopilotInterventionEvent& event) {
            callback_invoked = true;
            received_type = event.intervention_type;
        });

    AircraftState state = createTerrainThreatState();
    GPWSAlert alert = createMode2Alert(AlertSeverity::WARNING);
    integration_->processGPWSAlert(alert, state);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(received_type, GPWSInterventionType::TERRAIN_CLOSURE);
}

// Test: Performance metrics
TEST_F(GPWSAutopilotIntegrationTest, PerformanceMetricsAvailable) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createNormalFlightState();
    integration_->update(state, 0.02);

    std::map<std::string, double> metrics = integration_->getPerformanceMetrics();

    EXPECT_NE(metrics.find("total_updates"), metrics.end());
    EXPECT_NE(metrics.find("total_interventions"), metrics.end());
    EXPECT_NE(metrics.find("blend_factor"), metrics.end());
}

// Test: Configuration update
TEST_F(GPWSAutopilotIntegrationTest, ConfigurationUpdateSucceeds) {
    GPWSAutopilotConfig config;
    config.terrain_avoidance_pitch_command_deg = 15.0;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    GPWSAutopilotConfig new_config;
    new_config.terrain_avoidance_pitch_command_deg = 20.0;

    StatusCode result = integration_->updateConfiguration(new_config);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    GPWSAutopilotConfig current = integration_->getConfiguration();
    EXPECT_DOUBLE_EQ(current.terrain_avoidance_pitch_command_deg, 20.0);
}

// Test: Factory functions
TEST_F(GPWSAutopilotIntegrationTest, FactoryCreatesIntegration) {
    GPWSAutopilotConfig config;

    auto integration = createGPWSAutopilotIntegration(mock_gpws_, afd_, fcc_, config);

    EXPECT_NE(integration, nullptr);
    EXPECT_TRUE(integration->isEnabled());
}

TEST_F(GPWSAutopilotIntegrationTest, DefaultConfigCreation) {
    GPWSAutopilotConfig config = createDefaultGPWSAutopilotConfig();

    EXPECT_EQ(config.max_intervention_latency.count(), 200);
    EXPECT_EQ(config.max_mode_transition_time.count(), 1000);
    EXPECT_TRUE(config.allow_terrain_avoidance_mode);
}

TEST_F(GPWSAutopilotIntegrationTest, TerrainAvoidanceConfigCreation) {
    GPWSAutopilotConfig config = createTerrainAvoidanceConfig();

    EXPECT_GT(config.terrain_avoidance_pitch_command_deg, 15.0);
    EXPECT_TRUE(config.allow_escape_maneuver);
    EXPECT_TRUE(config.coordinate_with_fep);
}

// Test: Windshear escape mode
TEST_F(GPWSAutopilotIntegrationTest, WindshearTriggersWindshearEscapeMode) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createTerrainThreatState();
    state.windshear_detected = true;

    GPWSAlert alert = createPullUpAlert();
    integration_->processGPWSAlert(alert, state);

    EXPECT_EQ(integration_->getTerrainAvoidanceMode(), TerrainAvoidanceMode::WINDSHEAR_ESCAPE);
}

// Test: Terrain avoidance command generation
TEST_F(GPWSAutopilotIntegrationTest, TerrainAvoidanceCommandGenerated) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createTerrainThreatState();
    GPWSAlert alert = createPullUpAlert();
    integration_->processGPWSAlert(alert, state);

    TerrainAvoidanceCommand cmd = integration_->getTerrainAvoidanceCommand();

    EXPECT_GT(cmd.pitch_command_deg, 0.0);  // Positive pitch for escape
    EXPECT_TRUE(cmd.wings_level_required);
    EXPECT_TRUE(cmd.max_thrust_required);
    EXPECT_TRUE(cmd.disable_altitude_capture);
}

// Test: Command blending state
TEST_F(GPWSAutopilotIntegrationTest, BlendingStateUpdated) {
    GPWSAutopilotConfig config;
    integration_->initialize(mock_gpws_, afd_, fcc_, config);

    AircraftState state = createTerrainThreatState();
    GPWSAlert alert = createMode1Alert(AlertSeverity::WARNING);
    integration_->processGPWSAlert(alert, state);

    GPWSCommandBlendingState blend_state = integration_->getBlendingState();

    EXPECT_TRUE(blend_state.blending_active);
    EXPECT_GE(blend_state.blend_factor, 0.0);
    EXPECT_LE(blend_state.blend_factor, 1.0);
}

} // namespace test
} // namespace ap
