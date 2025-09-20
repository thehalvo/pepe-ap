#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "tcas_resolution_advisory_integration.h"
#include "tcas_interface.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "timing_requirements_verification.h"
#include "aural_alert_integration.h"
#include <thread>
#include <chrono>

using namespace ap;
using namespace testing;

// Mock TCAS Interface
class MockTCASInterface : public TCASInterface {
public:
    MockTCASInterface() : TCASInterface(nullptr, nullptr, nullptr) {}

    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, start, (), (override));
    MOCK_METHOD(StatusCode, stop, (), (override));
    MOCK_METHOD(TCASStatus, getStatus, (), (const, override));
    MOCK_METHOD(ResolutionAdvisory, getCurrentResolutionAdvisory, (), (const, override));
    MOCK_METHOD(void, setResolutionAdvisoryCallback,
                (std::function<void(const ResolutionAdvisory&)>), (override));
    MOCK_METHOD(StatusCode, processTrafficData, (), (override));
};

// Mock Flight Control Computer
class MockFlightControlComputer : public FlightControlComputer {
public:
    MockFlightControlComputer() : FlightControlComputer() {}

    MOCK_METHOD(StatusCode, setVerticalCommand, (const FCCVerticalCommand&), (override));
    MOCK_METHOD(VerticalCommandStatus, getVerticalCommandStatus, (), (const, override));
    MOCK_METHOD(std::map<std::string, double>, getHealthMetrics, (), (const, override));
};

// Mock Timing Verifier
class MockTimingVerifierRA : public TimingRequirementsVerification {
public:
    MockTimingVerifierRA() : TimingRequirementsVerification() {}

    MOCK_METHOD(void, registerRequirement,
                (const std::string&, RequirementType, double, const std::string&), (override));
    MOCK_METHOD(void, recordMeasurement, (const std::string&, double), (override));
    MOCK_METHOD(std::shared_ptr<CertificationEvidenceDatabase>, getCertificationDatabase, (), (override));
};

class TCASResolutionAdvisoryIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create mocks
        tcas_interface_ = std::make_shared<MockTCASInterface>();
        fcc_ = std::make_shared<MockFlightControlComputer>();
        timing_verifier_ = std::make_shared<MockTimingVerifierRA>();

        // Create system under test
        ra_integration_ = std::make_unique<TCASResolutionAdvisoryIntegration>(
            tcas_interface_, fcc_, timing_verifier_);

        // Create test aircraft state
        createTestAircraftState();

        // Create autopilot
        autopilot_ = std::make_unique<AutopilotFlightDirector>();
        autopilot_->initialize();
    }

    void TearDown() override {
        // Cleanup
    }

    void createTestAircraftState() {
        test_aircraft_state_.altitude = 5000.0;
        test_aircraft_state_.vertical_speed = 0.0;
        test_aircraft_state_.airspeed = 250.0;
        test_aircraft_state_.ground_speed = 245.0;
        test_aircraft_state_.attitude.pitch = 2.5;
        test_aircraft_state_.attitude.roll = 0.0;
        test_aircraft_state_.attitude.yaw = 90.0;
        test_aircraft_state_.flaps_position = 0.0;
        test_aircraft_state_.control_column_position = 0.0;
        test_aircraft_state_.control_wheel_position = 0.0;
        test_aircraft_state_.timestamp = std::chrono::steady_clock::now();
    }

    ResolutionAdvisory createTestRA(ResolutionAdvisoryCommand command, bool active = true) {
        ResolutionAdvisory ra;
        ra.command = command;
        ra.target_vertical_rate_fpm = 1500.0;
        ra.minimum_vertical_rate_fpm = 1200.0;
        ra.maximum_vertical_rate_fpm = 1800.0;
        ra.is_active = active;
        ra.threat_transponder_code = 0x123456;
        ra.issue_time = std::chrono::steady_clock::now();
        return ra;
    }

    std::shared_ptr<MockTCASInterface> tcas_interface_;
    std::shared_ptr<MockFlightControlComputer> fcc_;
    std::shared_ptr<MockTimingVerifierRA> timing_verifier_;
    std::unique_ptr<TCASResolutionAdvisoryIntegration> ra_integration_;
    std::unique_ptr<AutopilotFlightDirector> autopilot_;

    AircraftState test_aircraft_state_;
};

// Test initialization
TEST_F(TCASResolutionAdvisoryIntegrationTest, InitializeSystem) {
    EXPECT_CALL(*timing_verifier_, registerRequirement("TCAS_RA_RESPONSE", _, 300.0, _))
        .Times(1);
    EXPECT_CALL(*timing_verifier_, registerRequirement("TCAS_RA_PROCESSING", _, 25.0, _))
        .Times(1);

    EXPECT_CALL(*tcas_interface_, setResolutionAdvisoryCallback(_))
        .Times(1);

    EXPECT_EQ(ra_integration_->initialize(), StatusCode::OK);
}

// Test RA command calculation
TEST_F(TCASResolutionAdvisoryIntegrationTest, CalculateFCCCommand) {
    ra_integration_->initialize();

    FCCVerticalCommand command;

    // Test CLIMB command
    auto ra = createTestRA(ResolutionAdvisoryCommand::CLIMB);
    auto status = ra_integration_->calculateFCCCommand(ra, test_aircraft_state_, command);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(command.is_ra_command);
    EXPECT_EQ(command.mode, VerticalControlMode::TCAS_RA);
    EXPECT_GE(command.target_vertical_rate, 1200.0);
    EXPECT_EQ(command.priority, CommandPriority::CRITICAL);

    // Test DESCEND command
    ra = createTestRA(ResolutionAdvisoryCommand::DESCEND);
    ra.target_vertical_rate_fpm = -1500.0;
    status = ra_integration_->calculateFCCCommand(ra, test_aircraft_state_, command);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_LE(command.target_vertical_rate, -300.0);

    // Test LEVEL OFF command
    ra = createTestRA(ResolutionAdvisoryCommand::LEVEL_OFF);
    status = ra_integration_->calculateFCCCommand(ra, test_aircraft_state_, command);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_NEAR(command.target_vertical_rate, 0.0, 0.1);

    // Test DO NOT CLIMB command
    ra = createTestRA(ResolutionAdvisoryCommand::DO_NOT_CLIMB);
    test_aircraft_state_.vertical_speed = 500.0;  // Currently climbing
    status = ra_integration_->calculateFCCCommand(ra, test_aircraft_state_, command);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_LE(command.target_vertical_rate, 0.0);
    EXPECT_TRUE(command.limit_climb);
}

// Test RA response timing
TEST_F(TCASResolutionAdvisoryIntegrationTest, RAResponseTiming) {
    EXPECT_CALL(*tcas_interface_, setResolutionAdvisoryCallback(_))
        .Times(1);

    ra_integration_->initialize();

    // Create RA
    auto ra = createTestRA(ResolutionAdvisoryCommand::CLIMB);

    // Expect FCC command to be sent
    FCCVerticalCommand expected_command;
    expected_command.mode = VerticalControlMode::TCAS_RA;
    expected_command.is_ra_command = true;

    VerticalCommandStatus fcc_status;
    fcc_status.ra_mode_active = true;

    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .WillOnce(Return(StatusCode::OK));

    EXPECT_CALL(*fcc_, getVerticalCommandStatus())
        .WillOnce(Return(fcc_status));

    EXPECT_CALL(*timing_verifier_, recordMeasurement("TCAS_RA_RESPONSE", _))
        .WillOnce([](const std::string&, double time_ms) {
            EXPECT_LT(time_ms, 300.0);  // Must be less than 300ms
        });

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(ra));

    auto start = std::chrono::steady_clock::now();
    auto status = ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);
    auto end = std::chrono::steady_clock::now();

    EXPECT_EQ(status, StatusCode::OK);

    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    EXPECT_LT(duration.count(), 300);  // Must respond within 300ms
}

// Test RA state transitions
TEST_F(TCASResolutionAdvisoryIntegrationTest, RAStateTransitions) {
    ra_integration_->initialize();

    // Initial state
    EXPECT_EQ(ra_integration_->getCurrentRAState(), RAState::NO_RA);

    // Issue RA
    auto ra = createTestRA(ResolutionAdvisoryCommand::CLIMB);

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(ra));

    VerticalCommandStatus fcc_status;
    fcc_status.ra_mode_active = true;

    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .WillOnce(Return(StatusCode::OK));
    EXPECT_CALL(*fcc_, getVerticalCommandStatus())
        .WillOnce(Return(fcc_status));

    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

    EXPECT_EQ(ra_integration_->getCurrentRAState(), RAState::RA_ISSUED);

    // Clear RA
    ra.is_active = false;

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(ra));

    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .WillOnce(Return(StatusCode::OK));

    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

    // State should transition through RA_CLEARED to NO_RA
}

// Test RA inhibition
TEST_F(TCASResolutionAdvisoryIntegrationTest, RAInhibition) {
    ra_integration_->initialize();

    // Test altitude-based inhibition
    test_aircraft_state_.altitude = 500.0;  // Below 1000 feet

    EXPECT_TRUE(ra_integration_->isRAInhibited(test_aircraft_state_));

    test_aircraft_state_.altitude = 2000.0;  // Above threshold

    EXPECT_FALSE(ra_integration_->isRAInhibited(test_aircraft_state_));

    // Test manual inhibition
    EXPECT_EQ(ra_integration_->inhibitRA(true), StatusCode::OK);

    auto ra = createTestRA(ResolutionAdvisoryCommand::CLIMB);

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(ra));

    // FCC command should not be sent when inhibited
    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .Times(0);

    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);
}

// Test pilot override detection
TEST_F(TCASResolutionAdvisoryIntegrationTest, PilotOverrideDetection) {
    ra_integration_->initialize();

    // No override initially
    EXPECT_FALSE(ra_integration_->detectPilotOverride(test_aircraft_state_));

    // Control column input
    test_aircraft_state_.control_column_position = 0.5;
    EXPECT_TRUE(ra_integration_->detectPilotOverride(test_aircraft_state_));

    test_aircraft_state_.control_column_position = 0.0;

    // Control wheel input
    test_aircraft_state_.control_wheel_position = -0.3;
    EXPECT_TRUE(ra_integration_->detectPilotOverride(test_aircraft_state_));
}

// Test RA compliance monitoring
TEST_F(TCASResolutionAdvisoryIntegrationTest, RAComplianceMonitoring) {
    ra_integration_->initialize();

    // Issue climb RA
    auto ra = createTestRA(ResolutionAdvisoryCommand::CLIMB);
    ra.target_vertical_rate_fpm = 1500.0;

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillRepeatedly(Return(ra));

    VerticalCommandStatus fcc_status;
    fcc_status.ra_mode_active = true;

    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .WillRepeatedly(Return(StatusCode::OK));
    EXPECT_CALL(*fcc_, getVerticalCommandStatus())
        .WillRepeatedly(Return(fcc_status));

    // Process RA
    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

    // Simulate compliance
    test_aircraft_state_.vertical_speed = 1400.0;  // Close to target

    auto status = ra_integration_->monitorRACompliance(ra, test_aircraft_state_, *autopilot_);
    EXPECT_EQ(status, StatusCode::OK);

    // Simulate non-compliance
    test_aircraft_state_.vertical_speed = 500.0;  // Far from target

    status = ra_integration_->monitorRACompliance(ra, test_aircraft_state_, *autopilot_);
    EXPECT_EQ(status, StatusCode::OK);  // Should attempt corrective action
}

// Test different RA commands
TEST_F(TCASResolutionAdvisoryIntegrationTest, VariousRACommands) {
    ra_integration_->initialize();

    struct TestCase {
        ResolutionAdvisoryCommand command;
        double initial_vs;
        double expected_min_vs;
        double expected_max_vs;
    };

    std::vector<TestCase> test_cases = {
        {ResolutionAdvisoryCommand::CLIMB, 0.0, 300.0, 4000.0},
        {ResolutionAdvisoryCommand::DESCEND, 0.0, -4000.0, -300.0},
        {ResolutionAdvisoryCommand::INCREASE_CLIMB, 500.0, 1000.0, 4000.0},
        {ResolutionAdvisoryCommand::INCREASE_DESCENT, -500.0, -4000.0, -1000.0},
        {ResolutionAdvisoryCommand::MAINTAIN_VERTICAL_SPEED, 1000.0, 900.0, 1100.0},
        {ResolutionAdvisoryCommand::LEVEL_OFF, 1000.0, -100.0, 100.0},
        {ResolutionAdvisoryCommand::DO_NOT_CLIMB, 500.0, -4000.0, 0.0},
        {ResolutionAdvisoryCommand::DO_NOT_DESCEND, -500.0, 0.0, 4000.0}
    };

    for (const auto& test : test_cases) {
        test_aircraft_state_.vertical_speed = test.initial_vs;

        auto ra = createTestRA(test.command);
        FCCVerticalCommand command;

        auto status = ra_integration_->calculateFCCCommand(ra, test_aircraft_state_, command);

        EXPECT_EQ(status, StatusCode::OK);
        EXPECT_GE(command.target_vertical_rate, test.expected_min_vs);
        EXPECT_LE(command.target_vertical_rate, test.expected_max_vs);
    }
}

// Test RA history tracking
TEST_F(TCASResolutionAdvisoryIntegrationTest, RAHistoryTracking) {
    ra_integration_->initialize();

    // Process multiple RAs
    std::vector<ResolutionAdvisoryCommand> commands = {
        ResolutionAdvisoryCommand::CLIMB,
        ResolutionAdvisoryCommand::INCREASE_CLIMB,
        ResolutionAdvisoryCommand::LEVEL_OFF
    };

    VerticalCommandStatus fcc_status;
    fcc_status.ra_mode_active = true;

    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .WillRepeatedly(Return(StatusCode::OK));
    EXPECT_CALL(*fcc_, getVerticalCommandStatus())
        .WillRepeatedly(Return(fcc_status));

    for (auto cmd : commands) {
        auto ra = createTestRA(cmd);

        EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
            .WillOnce(Return(ra));

        ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Clear RA
    auto clear_ra = createTestRA(ResolutionAdvisoryCommand::NONE, false);
    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(clear_ra));

    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

    // Check history
    auto history = ra_integration_->getRAHistory();
    EXPECT_GE(history.size(), commands.size());
}

// Test performance metrics
TEST_F(TCASResolutionAdvisoryIntegrationTest, PerformanceMetrics) {
    ra_integration_->initialize();

    auto metrics = ra_integration_->getPerformanceMetrics();

    EXPECT_TRUE(metrics.find("ra_response_time_avg_ms") != metrics.end());
    EXPECT_TRUE(metrics.find("ra_compliance_rate") != metrics.end());
    EXPECT_TRUE(metrics.find("ra_success_rate") != metrics.end());
    EXPECT_TRUE(metrics.find("total_ra_count") != metrics.end());
}

// Test autopilot mode handling
TEST_F(TCASResolutionAdvisoryIntegrationTest, AutopilotModeHandling) {
    ra_integration_->initialize();

    // Engage altitude hold
    autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD);
    autopilot_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 5000.0);

    // Issue RA
    auto ra = createTestRA(ResolutionAdvisoryCommand::CLIMB);

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(ra));

    VerticalCommandStatus fcc_status;
    fcc_status.ra_mode_active = true;

    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .WillOnce(Return(StatusCode::OK));
    EXPECT_CALL(*fcc_, getVerticalCommandStatus())
        .WillOnce(Return(fcc_status));

    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

    // Altitude hold should be disengaged
    EXPECT_FALSE(autopilot_->isModeActive(AutopilotMode::ALTITUDE_HOLD));

    // Clear RA
    ra.is_active = false;

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(ra));

    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .WillOnce(Return(StatusCode::OK));

    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

    // Altitude hold should be re-engaged at current altitude
    EXPECT_TRUE(autopilot_->isModeActive(AutopilotMode::ALTITUDE_HOLD));
}

// Test concurrent access and thread safety
TEST_F(TCASResolutionAdvisoryIntegrationTest, ThreadSafety) {
    ra_integration_->initialize();

    std::vector<std::thread> threads;

    // Thread 1: Process RAs
    threads.emplace_back([this]() {
        for (int i = 0; i < 50; ++i) {
            EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
                .WillOnce(Return(createTestRA(ResolutionAdvisoryCommand::CLIMB)));

            ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });

    // Thread 2: Query state
    threads.emplace_back([this]() {
        for (int i = 0; i < 100; ++i) {
            auto state = ra_integration_->getCurrentRAState();
            auto active = ra_integration_->isRAActive();
            auto ra = ra_integration_->getActiveRA();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });

    // Thread 3: Query metrics
    threads.emplace_back([this]() {
        for (int i = 0; i < 100; ++i) {
            auto metrics = ra_integration_->getPerformanceMetrics();
            auto history = ra_integration_->getRAHistory();
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
    });

    // Join all threads
    for (auto& t : threads) {
        t.join();
    }
}

// Test error handling
TEST_F(TCASResolutionAdvisoryIntegrationTest, ErrorHandling) {
    ra_integration_->initialize();

    // Test FCC command failure
    auto ra = createTestRA(ResolutionAdvisoryCommand::CLIMB);

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(ra));

    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .WillOnce(Return(StatusCode::ERROR_DEVICE_FAILURE));

    auto status = ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);
    EXPECT_NE(status, StatusCode::OK);

    // Test FCC rejection
    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(ra));

    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .WillOnce(Return(StatusCode::OK));

    VerticalCommandStatus fcc_status;
    fcc_status.ra_mode_active = false;  // FCC rejects RA

    EXPECT_CALL(*fcc_, getVerticalCommandStatus())
        .WillOnce(Return(fcc_status));

    status = ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);
    EXPECT_NE(status, StatusCode::OK);
}

// Test aural alert integration
TEST_F(TCASResolutionAdvisoryIntegrationTest, AuralAlertIntegration) {
    ra_integration_->initialize();

    // Create aural alert system
    auto aural_system = std::make_shared<AuralAlertIntegration>();
    aural_system->initialize();
    autopilot_->setAuralAlertSystem(aural_system);

    // Issue RA
    auto ra = createTestRA(ResolutionAdvisoryCommand::CLIMB);

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(ra));

    VerticalCommandStatus fcc_status;
    fcc_status.ra_mode_active = true;

    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .WillOnce(Return(StatusCode::OK));
    EXPECT_CALL(*fcc_, getVerticalCommandStatus())
        .WillOnce(Return(fcc_status));

    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

    // Verify aural alert was triggered
    auto active_alerts = aural_system->getActiveAlerts();
    bool ra_alert_found = false;
    for (const auto& alert : active_alerts) {
        if (alert.type == AuralAlertType::TCAS_RA) {
            ra_alert_found = true;
            break;
        }
    }
    EXPECT_TRUE(ra_alert_found);
}

// Integration test with full RA scenario
TEST_F(TCASResolutionAdvisoryIntegrationTest, FullRAScenario) {
    ra_integration_->initialize();

    // Scenario: Traffic conflict requiring climb RA
    test_aircraft_state_.altitude = 5000.0;
    test_aircraft_state_.vertical_speed = 0.0;

    // 1. Issue climb RA
    auto climb_ra = createTestRA(ResolutionAdvisoryCommand::CLIMB);
    climb_ra.target_vertical_rate_fpm = 1500.0;

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(climb_ra));

    VerticalCommandStatus fcc_status;
    fcc_status.ra_mode_active = true;

    EXPECT_CALL(*fcc_, setVerticalCommand(_))
        .Times(AtLeast(1))
        .WillRepeatedly(Return(StatusCode::OK));

    EXPECT_CALL(*fcc_, getVerticalCommandStatus())
        .WillRepeatedly(Return(fcc_status));

    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

    EXPECT_TRUE(ra_integration_->isRAActive());
    EXPECT_EQ(ra_integration_->getCurrentRAState(), RAState::RA_ISSUED);

    // 2. Aircraft complies
    test_aircraft_state_.vertical_speed = 1450.0;

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(climb_ra));

    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

    // 3. RA strengthens
    auto increase_climb_ra = createTestRA(ResolutionAdvisoryCommand::INCREASE_CLIMB);
    increase_climb_ra.target_vertical_rate_fpm = 2000.0;

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(increase_climb_ra));

    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

    // 4. RA clears
    auto clear_ra = createTestRA(ResolutionAdvisoryCommand::NONE, false);

    EXPECT_CALL(*tcas_interface_, getCurrentResolutionAdvisory())
        .WillOnce(Return(clear_ra));

    ra_integration_->processResolutionAdvisory(test_aircraft_state_, *autopilot_);

    EXPECT_FALSE(ra_integration_->isRAActive());

    // Check metrics
    auto metrics = ra_integration_->getPerformanceMetrics();
    EXPECT_GT(metrics["total_ra_count"], 0);

    // Check history
    auto history = ra_integration_->getRAHistory();
    EXPECT_GE(history.size(), 2);  // At least initial climb and clear
}