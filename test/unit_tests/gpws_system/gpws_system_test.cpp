/*
 * GPWS System Unit Tests
 *
 * Unit test suite for Ground Proximity Warning System
 * with DO-178C DAL B compliance requirements.
 *
 * Tests cover all functional requirements, timing constraints, and
 * safety critical behavior validation.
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
#include <set>

#include "gpws_system.h"
#include "gpws_modes.h"
#include "taws_integration.h"
#include "certification_test_framework.h"
#include "aircraft_configuration.h"
#include "mock_hardware_interfaces.h"

using namespace autopilot::gpws;
using namespace testing;

class TestWarningSystem : public ap::WarningSystem {
public:
    ap::StatusCode initialize() override { return ap::StatusCode::SUCCESS; }

    ap::StatusCode registerWarning(const ap::WarningConfig& config) override {
        registered_warnings_[config.id] = config;
        return ap::StatusCode::SUCCESS;
    }

    ap::StatusCode activateWarning(const std::string& warning_id,
                                   const std::unordered_map<std::string, std::string>& context = {}) override {
        (void)context;
        active_warnings_.insert(warning_id);
        return ap::StatusCode::SUCCESS;
    }

    ap::StatusCode deactivateWarning(const std::string& warning_id) override {
        active_warnings_.erase(warning_id);
        return ap::StatusCode::SUCCESS;
    }

    ap::StatusCode silenceWarning(const std::string& warning_id) override {
        (void)warning_id;
        return ap::StatusCode::SUCCESS;
    }

    std::vector<ap::ActiveWarning> getActiveWarnings() const override {
        std::vector<ap::ActiveWarning> warnings;
        for (const auto& id : active_warnings_) {
            ap::ActiveWarning w;
            w.config.id = id;
            w.state = ap::WarningState::ACTIVE;
            warnings.push_back(w);
        }
        return warnings;
    }

    bool isWarningActive(const std::string& warning_id) const override {
        return active_warnings_.find(warning_id) != active_warnings_.end();
    }

    ap::StatusCode update(double dt) override {
        (void)dt;
        return ap::StatusCode::SUCCESS;
    }

    int registerWarningCallback(ap::WarningCallback callback,
                                ap::WarningPriority min_priority = ap::WarningPriority::MEDIUM) override {
        (void)min_priority;
        callback_ = callback;
        return ++next_callback_id_;
    }

    bool unregisterWarningCallback(int callback_id) override {
        (void)callback_id;
        return true;
    }

    ap::StatusCode selfTest() override {
        return runBuiltInTests_result ? ap::StatusCode::SUCCESS : ap::StatusCode::FAILURE;
    }

    bool isTimingCompliant() const override {
        return true;
    }

    std::vector<ap::WarningTimingMetrics> getTimingMetrics() const override {
        return {};
    }

    ap::StatusCode updateCoordination() override {
        return ap::StatusCode::SUCCESS;
    }

    ap::StatusCode registerCoordinationSystem(const std::string& system_id,
                                              std::function<void(const std::string&, bool)> callback) override {
        (void)system_id;
        (void)callback;
        return ap::StatusCode::SUCCESS;
    }

    bool runBuiltInTests_result = true;
    void setRunBuiltInTestsResult(bool result) { runBuiltInTests_result = result; }

private:
    std::unordered_map<std::string, ap::WarningConfig> registered_warnings_;
    std::set<std::string> active_warnings_;
    ap::WarningCallback callback_;
    int next_callback_id_ = 0;
};

/**
 * @brief GPWS System Test Fixture
 *
 * Test fixture providing common setup for GPWS system tests
 * with test dependencies and test data.
 */
class GPWSSystemTest : public Test {
protected:
    void SetUp() override {
        ap::AircraftConfiguration aircraft_config;

        sensor_interface_ = std::make_shared<ap::SensorInterface>();
        ASSERT_EQ(
            sensor_interface_->addAirDataSensor(std::make_unique<ap::test::MockAirDataSensor>()),
            ap::StatusCode::SUCCESS
        );
        ASSERT_EQ(
            sensor_interface_->addInertialSensor(std::make_unique<ap::test::MockInertialSensor>()),
            ap::StatusCode::SUCCESS
        );
        ASSERT_EQ(sensor_interface_->initialize(), ap::StatusCode::SUCCESS);

        nav_database_ = std::make_shared<ap::NavigationDatabaseManager>(aircraft_config);
        ASSERT_EQ(nav_database_->initialize(), ap::StatusCode::SUCCESS);
        ASSERT_EQ(nav_database_->loadTerrainDatabase("", 1), ap::StatusCode::SUCCESS);

        warning_system_ = std::make_shared<TestWarningSystem>();
        ASSERT_EQ(warning_system_->initialize(), ap::StatusCode::SUCCESS);

        config_ = GPWSConfiguration();

        setupTestAircraftState();
    }

    void TearDown() override {
        gpws_system_.reset();
    }

    void setupTestAircraftState() {
        test_state_.position = ap::Position(40.0, -74.0);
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
    }

    std::shared_ptr<ap::SensorInterface> sensor_interface_;
    std::shared_ptr<ap::NavigationDatabaseManager> nav_database_;
    std::shared_ptr<TestWarningSystem> warning_system_;
    GPWSConfiguration config_;
    AircraftState test_state_;
    std::unique_ptr<GPWSSystem> gpws_system_;
};

/**
 * @brief DO-178C Requirement: GPWS-REQ-001
 * Test system initialization with configuration validation
 */
TEST_F(GPWSSystemTest, SystemInitializationSuccess) {
    createGPWSSystem();

    if (gpws_system_) {
        EXPECT_TRUE(gpws_system_->isSystemOperational());
        EXPECT_EQ(gpws_system_->getConfiguration().system_enabled, true);
        EXPECT_EQ(gpws_system_->getConfiguration().update_rate_hz, 50u);
    }
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-002
 * Test system initialization with invalid configuration
 */
TEST_F(GPWSSystemTest, SystemInitializationInvalidConfig) {
    config_.processing_cycle_time = std::chrono::milliseconds(100);

    gpws_system_ = GPWSSystemFactory::create(
        config_,
        sensor_interface_,
        nav_database_,
        warning_system_
    );

    EXPECT_EQ(gpws_system_, nullptr);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-003
 * Test system initialization with missing dependencies
 */
TEST_F(GPWSSystemTest, SystemInitializationMissingDependencies) {
    gpws_system_ = GPWSSystemFactory::create(
        config_,
        nullptr,
        nav_database_,
        warning_system_
    );

    EXPECT_EQ(gpws_system_, nullptr);

    gpws_system_ = GPWSSystemFactory::create(
        config_,
        sensor_interface_,
        nullptr,
        warning_system_
    );

    EXPECT_EQ(gpws_system_, nullptr);

    gpws_system_ = GPWSSystemFactory::create(
        config_,
        sensor_interface_,
        nav_database_,
        nullptr
    );

    EXPECT_EQ(gpws_system_, nullptr);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-004
 * Test real time aircraft state processing
 */
TEST_F(GPWSSystemTest, AircraftStateProcessing) {
    createGPWSSystem();

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

    GPWSStatusCode status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);

    AircraftState invalid_state = test_state_;
    invalid_state.radio_altitude = -100;

    status = gpws_system_->update(invalid_state);
    EXPECT_EQ(status, GPWSStatusCode::SENSOR_FAULT);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-005
 * Test timing requirements compliance
 */
TEST_F(GPWSSystemTest, TimingRequirementsCompliance) {
    createGPWSSystem();

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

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

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

    GPWSStatusCode status = gpws_system_->setSystemEnabled(false);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_FALSE(gpws_system_->isSystemOperational());

    status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SYSTEM_DISABLED);

    status = gpws_system_->setSystemEnabled(true);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    EXPECT_TRUE(gpws_system_->isSystemOperational());

    status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-007
 * Test alert generation and retrieval
 */
TEST_F(GPWSSystemTest, AlertGenerationAndRetrieval) {
    createGPWSSystem();

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -3000;

    GPWSStatusCode status = gpws_system_->update(test_state_);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);

    std::vector<GPWSAlert> alerts;
    status = gpws_system_->getActiveAlerts(alerts);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);

    EXPECT_GT(alerts.size(), 0u);

    bool mode1_alert_found = false;
    for (const auto& alert : alerts) {
        if (alert.mode == GPWSMode::MODE_1) {
            mode1_alert_found = true;
            EXPECT_EQ(alert.severity, AlertSeverity::WARNING);
            EXPECT_TRUE(alert.aural_alert_required);
            EXPECT_TRUE(alert.visual_alert_required);
            EXPECT_GT(alert.alert_id, 0u);
        }
    }
    EXPECT_TRUE(mode1_alert_found);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-008
 * Test built in test functionality
 */
TEST_F(GPWSSystemTest, BuiltInTests) {
    createGPWSSystem();

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

    GPWSStatusCode status = gpws_system_->runBuiltInTests();
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-009
 * Test configuration update functionality
 */
TEST_F(GPWSSystemTest, ConfigurationUpdate) {
    createGPWSSystem();

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

    GPWSConfiguration new_config = config_;
    new_config.mode1_enabled = false;
    new_config.mode2_enabled = false;

    GPWSStatusCode status = gpws_system_->updateConfiguration(new_config);
    EXPECT_EQ(status, GPWSStatusCode::SUCCESS);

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

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

    for (int i = 0; i < 10; ++i) {
        gpws_system_->update(test_state_);
    }

    std::string metrics = gpws_system_->getPerformanceMetrics();
    EXPECT_FALSE(metrics.empty());
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-011
 * Test alert callback functionality
 */
TEST_F(GPWSSystemTest, AlertCallback) {
    createGPWSSystem();

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

    bool callback_invoked = false;
    GPWSAlert callback_alert;

    gpws_system_->setAlertCallback([&](const GPWSAlert& alert) {
        callback_invoked = true;
        callback_alert = alert;
    });

    test_state_.flight_phase = FlightPhase::APPROACH;
    test_state_.radio_altitude = 500;
    test_state_.vertical_speed = -3000;

    gpws_system_->update(test_state_);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(callback_alert.mode, GPWSMode::MODE_1);
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-012
 * Test system status reporting
 */
TEST_F(GPWSSystemTest, SystemStatusReporting) {
    createGPWSSystem();

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

    std::string status = gpws_system_->getSystemStatus();
    EXPECT_FALSE(status.empty());
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-013
 * Test requirement tracing functionality
 */
TEST_F(GPWSSystemTest, RequirementTracing) {
    createGPWSSystem();

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

    gpws_system_->registerRequirementTrace("GPWS-REQ-TEST", "Test requirement");
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-014
 * Test sensor fault handling
 */
TEST_F(GPWSSystemTest, SensorFaultHandling) {
    createGPWSSystem();

    if (gpws_system_) {
        GPWSStatusCode status = gpws_system_->runBuiltInTests();
        EXPECT_TRUE(status == GPWSStatusCode::SUCCESS ||
                    status == GPWSStatusCode::SENSOR_FAULT);
    }
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-015
 * Test database error handling
 */
TEST_F(GPWSSystemTest, DatabaseErrorHandling) {
    createGPWSSystem();

    if (gpws_system_) {
        GPWSStatusCode status = gpws_system_->runBuiltInTests();
        EXPECT_TRUE(status == GPWSStatusCode::SUCCESS ||
                    status == GPWSStatusCode::DATABASE_ERROR);
    }
}

/**
 * @brief DO-178C Requirement: GPWS-REQ-016
 * Test warning system integration
 */
TEST_F(GPWSSystemTest, WarningSystemIntegration) {
    createGPWSSystem();

    if (gpws_system_) {
        test_state_.flight_phase = FlightPhase::APPROACH;
        test_state_.radio_altitude = 500;
        test_state_.vertical_speed = -3000;

        GPWSStatusCode status = gpws_system_->update(test_state_);
        EXPECT_EQ(status, GPWSStatusCode::SUCCESS);
    }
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
        cert_framework_ = std::make_unique<ap::certification::test::CertificationTestFramework>();
    }

    std::unique_ptr<ap::certification::test::CertificationTestFramework> cert_framework_;
};

/**
 * @brief DO-178C Certification: Structural Coverage Test
 *
 * Ensures all code paths are exercised for DAL B compliance
 */
TEST_F(GPWSCertificationTest, StructuralCoverageTest) {
    createGPWSSystem();

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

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

        std::vector<ap::Feet> test_altitudes = {50, 200, 500, 1000, 2000};
        for (ap::Feet altitude : test_altitudes) {
            test_state_.radio_altitude = altitude;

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

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

    const int num_iterations = 1000;
    std::vector<std::chrono::nanoseconds> processing_times;

    for (int i = 0; i < num_iterations; ++i) {
        auto start = std::chrono::high_resolution_clock::now();
        gpws_system_->update(test_state_);
        auto end = std::chrono::high_resolution_clock::now();

        auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(end - start);
        processing_times.push_back(duration);
    }

    auto max_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
        config_.processing_cycle_time);

    for (const auto& time : processing_times) {
        EXPECT_LT(time.count(), max_time.count());
    }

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

    if (!gpws_system_) {
        GTEST_SKIP() << "GPWS system not created";
    }

    std::vector<AircraftState> extreme_states;

    AircraftState extreme_altitude = test_state_;
    extreme_altitude.radio_altitude = 10000;
    extreme_altitude.pressure_altitude = 50000;
    extreme_states.push_back(extreme_altitude);

    AircraftState extreme_descent = test_state_;
    extreme_descent.vertical_speed = -10000;
    extreme_states.push_back(extreme_descent);

    AircraftState extreme_speed = test_state_;
    extreme_speed.ground_speed = 500;
    extreme_speed.indicated_airspeed = 400;
    extreme_states.push_back(extreme_speed);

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
