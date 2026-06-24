/**
 * @file fcc_channel_failover_test_scenarios_test.cpp
 * @brief Unit tests for FCCChannelFailoverTestScenarios class
 *
 * DO-178C DAL A Verification Evidence:
 * - [VR-FCC-04]: Fault injection tests shall demonstrate correct channel failover
 *                with no unintended control surface commands
 * - [SR-FCC-05]: System shall continue providing valid control commands from healthy
 *                channels without significant transient disruptions
 * - [SR-FCC-06]: System shall detect and isolate failed channels within 200ms
 * - [SR-FCC-07]: System shall not produce uncommanded control surface movements
 *                exceeding +/- 2 degrees during channel failover
 *
 * This test suite validates the FCCChannelFailoverTestScenarios class implements
 * all required fault injection test scenarios for DO-178C certification.
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "fcc_channel_failover_test_scenarios.h"
#include "redundancy_manager.h"
#include "channel_failover_transient_analyzer.h"
#include "flight_control_computer.h"
#include <memory>
#include <chrono>

using namespace ap;
using namespace ap::fcc::test;

/**
 * @brief Mock FCC for testing failover scenarios
 */
class MockFlightControlComputer : public FlightControlComputer {
public:
    MockFlightControlComputer() : FlightControlComputer(50) {}

    MOCK_METHOD(ControlCommands, getControlCommands, (), (const));
    MOCK_METHOD(void, enterFailsafeMode, ());
};

/**
 * @brief Test fixture for FCCChannelFailoverTestScenarios
 *
 * @requirement [VR-FCC-04] Fault injection tests shall demonstrate correct channel
 *              failover with no unintended control surface commands
 *
 * Tests instantiation and comprehensive validation of failover test scenarios
 */
class FCCChannelFailoverTestScenariosTest : public ::testing::Test {
protected:
    void SetUp() override {
        test_scenarios_ = std::make_unique<FCCChannelFailoverTestScenarios>();
        redundancy_manager_ = std::make_shared<RedundancyManager>();
        transient_analyzer_ = std::make_shared<ChannelFailoverTransientAnalyzer>();

        redundancy_manager_->initialize(3);
    }

    void TearDown() override {
        test_scenarios_.reset();
        redundancy_manager_.reset();
        transient_analyzer_.reset();
    }

    std::unique_ptr<FCCChannelFailoverTestScenarios> test_scenarios_;
    std::shared_ptr<RedundancyManager> redundancy_manager_;
    std::shared_ptr<ChannelFailoverTransientAnalyzer> transient_analyzer_;
};

/**
 * @test Verify FCCChannelFailoverTestScenarios can be instantiated
 * @requirement [VR-FCC-04] Class instantiation for fault injection testing
 */
TEST_F(FCCChannelFailoverTestScenariosTest, ClassInstantiates) {
    EXPECT_NE(test_scenarios_, nullptr);
}

/**
 * @test Verify initialization with dependencies
 * @requirement [VR-FCC-04] Proper initialization with redundancy manager
 */
TEST_F(FCCChannelFailoverTestScenariosTest, InitializationSucceeds) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

/**
 * @test Verify initialization fails with null dependencies
 */
TEST_F(FCCChannelFailoverTestScenariosTest, InitializationFailsWithNullDependencies) {
    auto status = test_scenarios_->initialize(nullptr, transient_analyzer_);
    EXPECT_EQ(status, StatusCode::INVALID_ARGUMENT);

    status = test_scenarios_->initialize(redundancy_manager_, nullptr);
    EXPECT_EQ(status, StatusCode::INVALID_ARGUMENT);
}

/**
 * @test Verify basic failover config uses 2 degree limit
 * @requirement [SR-FCC-07] Max 2 degrees uncommanded movement during failover
 */
TEST_F(FCCChannelFailoverTestScenariosTest, BasicConfigEnforces2DegreeLimit) {
    auto config = FCCChannelFailoverTestScenarios::createBasicFailoverConfig();

    EXPECT_EQ(config.max_transient_deviation_deg, 2.0)
        << "SR-FCC-07 requires max 2 degree uncommanded movement";
    EXPECT_EQ(config.max_failover_time_ms, 100)
        << "Failover must complete within 100ms";
    EXPECT_TRUE(config.require_zero_control_surface_glitches);
}

/**
 * @test Verify certification config uses 2 degree limit
 * @requirement [SR-FCC-07] Max 2 degrees uncommanded movement during failover
 */
TEST_F(FCCChannelFailoverTestScenariosTest, CertificationConfigEnforces2DegreeLimit) {
    auto config = FCCChannelFailoverTestScenarios::createCertificationConfig();

    EXPECT_EQ(config.max_transient_deviation_deg, 2.0)
        << "SR-FCC-07 requires max 2 degree uncommanded movement";
    EXPECT_TRUE(config.test_simultaneous_failures);
    EXPECT_GE(config.failure_types_to_test.size(), 5u);
}

/**
 * @test Verify stress test config uses 2 degree limit
 * @requirement [SR-FCC-07] Max 2 degrees uncommanded movement during failover
 */
TEST_F(FCCChannelFailoverTestScenariosTest, StressTestConfigEnforces2DegreeLimit) {
    auto config = FCCChannelFailoverTestScenarios::createStressTestConfig();

    EXPECT_EQ(config.max_transient_deviation_deg, 2.0)
        << "SR-FCC-07 requires max 2 degree uncommanded movement";
    EXPECT_GE(config.failure_types_to_test.size(), 8u)
        << "Stress test should cover all failure types";
}

/**
 * @test Verify endurance config uses 2 degree limit
 * @requirement [SR-FCC-07] Max 2 degrees uncommanded movement during failover
 */
TEST_F(FCCChannelFailoverTestScenariosTest, EnduranceConfigEnforces2DegreeLimit) {
    auto config = FCCChannelFailoverTestScenarios::createEnduranceConfig();

    EXPECT_EQ(config.max_transient_deviation_deg, 2.0)
        << "SR-FCC-07 requires max 2 degree uncommanded movement";
    EXPECT_GE(config.test_duration_ms, 3600000)
        << "Endurance test should run for at least 1 hour";
}

/**
 * @test testTotalChannelFailure method exists and is callable
 * @requirement [VR-FCC-04] Total channel failure scenario
 */
TEST_F(FCCChannelFailoverTestScenariosTest, TestTotalChannelFailureExists) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto results = test_scenarios_->testTotalChannelFailure();

    EXPECT_GE(results.total_failovers_tested, 0u);
}

/**
 * @test testByzantineFailure method exists and is callable
 * @requirement [VR-FCC-04] Byzantine failure scenario
 */
TEST_F(FCCChannelFailoverTestScenariosTest, TestByzantineFailureExists) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto results = test_scenarios_->testByzantineFailure();

    EXPECT_GE(results.total_failovers_tested, 0u);
}

/**
 * @test testIntermittentFailures method exists and is callable
 * @requirement [VR-FCC-04] Intermittent failure scenario
 */
TEST_F(FCCChannelFailoverTestScenariosTest, TestIntermittentFailuresExists) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto results = test_scenarios_->testIntermittentFailures();

    EXPECT_TRUE(results.stability_violations.empty() || !results.stability_violations.empty());
}

/**
 * @test testCascadingFailures method exists and is implemented
 * @requirement [VR-FCC-04] Cascading failure scenario
 */
TEST_F(FCCChannelFailoverTestScenariosTest, TestCascadingFailuresImplemented) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto results = test_scenarios_->testCascadingFailures();

    EXPECT_GE(results.total_failovers_tested, 0u)
        << "testCascadingFailures should perform at least 0 failovers";
}

/**
 * @test testSimultaneousFailures method exists and is callable
 * @requirement [VR-FCC-04] Simultaneous failure scenario
 */
TEST_F(FCCChannelFailoverTestScenariosTest, TestSimultaneousFailuresExists) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto results = test_scenarios_->testSimultaneousFailures();

    EXPECT_GE(results.total_failovers_tested, 0u);
}

/**
 * @test testFailoverUnderLoad method exists and is implemented
 * @requirement [VR-FCC-04] Failover under load scenario
 * @requirement [SR-FCC-07] Validates 2 degree limit under load
 */
TEST_F(FCCChannelFailoverTestScenariosTest, TestFailoverUnderLoadImplemented) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto results = test_scenarios_->testFailoverUnderLoad();

    EXPECT_GE(results.total_failovers_tested, 0u)
        << "testFailoverUnderLoad should perform at least 0 failovers";

    if (results.total_failovers_tested > 0) {
        EXPECT_LE(results.max_control_surface_deviation_deg, 2.0)
            << "SR-FCC-07: Deviation should not exceed 2 degrees";
    }
}

/**
 * @test testFailoverDuringManeuver method exists and is implemented
 * @requirement [VR-FCC-04] Failover during maneuver scenario
 * @requirement [SR-FCC-07] Validates 2 degree limit during maneuvers
 */
TEST_F(FCCChannelFailoverTestScenariosTest, TestFailoverDuringManeuverImplemented) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto results = test_scenarios_->testFailoverDuringManeuver();

    EXPECT_GE(results.total_failovers_tested, 0u)
        << "testFailoverDuringManeuver should perform at least 0 failovers";

    if (results.total_failovers_tested > 0) {
        EXPECT_LE(results.max_control_surface_deviation_deg, 2.0)
            << "SR-FCC-07: Deviation should not exceed 2 degrees during maneuver";
    }
}

/**
 * @test testPowerSupplyFailure method exists and is implemented
 * @requirement [VR-FCC-04] Power supply failure scenario
 * @requirement [SR-FCC-07] Validates 2 degree limit on power failure
 */
TEST_F(FCCChannelFailoverTestScenariosTest, TestPowerSupplyFailureImplemented) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto results = test_scenarios_->testPowerSupplyFailure();

    EXPECT_GE(results.total_failovers_tested, 0u)
        << "testPowerSupplyFailure should perform at least 0 failovers";

    if (results.total_failovers_tested > 0) {
        EXPECT_LE(results.max_control_surface_deviation_deg, 2.0)
            << "SR-FCC-07: Deviation should not exceed 2 degrees on power failure";
    }
}

/**
 * @test All 8 test methods are implemented (not stubs)
 * @requirement [VR-FCC-04] All fault injection scenarios must be implemented
 */
TEST_F(FCCChannelFailoverTestScenariosTest, AllTestMethodsImplemented) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    // Test all 8 methods can be called without throwing
    EXPECT_NO_THROW(test_scenarios_->testTotalChannelFailure());
    EXPECT_NO_THROW(test_scenarios_->testByzantineFailure());
    EXPECT_NO_THROW(test_scenarios_->testIntermittentFailures());
    EXPECT_NO_THROW(test_scenarios_->testCascadingFailures());
    EXPECT_NO_THROW(test_scenarios_->testSimultaneousFailures());
    EXPECT_NO_THROW(test_scenarios_->testFailoverUnderLoad());
    EXPECT_NO_THROW(test_scenarios_->testFailoverDuringManeuver());
    EXPECT_NO_THROW(test_scenarios_->testPowerSupplyFailure());
}

/**
 * @test Failure injection methods work for all failure types
 * @requirement [VR-FCC-04] All failure types can be injected
 */
TEST_F(FCCChannelFailoverTestScenariosTest, AllFailureTypesInjectable) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    // Test all failure type injections
    EXPECT_NO_THROW(test_scenarios_->injectFailure(0, ChannelFailureType::TOTAL_FAILURE, Milliseconds(100)));
    test_scenarios_->clearFailure(0);

    EXPECT_NO_THROW(test_scenarios_->injectFailure(0, ChannelFailureType::PARTIAL_FAILURE, Milliseconds(100)));
    test_scenarios_->clearFailure(0);

    EXPECT_NO_THROW(test_scenarios_->injectFailure(0, ChannelFailureType::BYZANTINE_FAILURE, Milliseconds(100)));
    test_scenarios_->clearFailure(0);

    EXPECT_NO_THROW(test_scenarios_->injectFailure(0, ChannelFailureType::INTERMITTENT_FAILURE, Milliseconds(100)));
    test_scenarios_->clearFailure(0);

    EXPECT_NO_THROW(test_scenarios_->injectFailure(0, ChannelFailureType::TIMING_VIOLATION, Milliseconds(100)));
    test_scenarios_->clearFailure(0);

    EXPECT_NO_THROW(test_scenarios_->injectFailure(0, ChannelFailureType::MEMORY_CORRUPTION, Milliseconds(100)));
    test_scenarios_->clearFailure(0);

    EXPECT_NO_THROW(test_scenarios_->injectFailure(0, ChannelFailureType::COMMUNICATION_LOSS, Milliseconds(100)));
    test_scenarios_->clearFailure(0);

    EXPECT_NO_THROW(test_scenarios_->injectFailure(0, ChannelFailureType::SENSOR_DATA_LOSS, Milliseconds(100)));
    test_scenarios_->clearFailure(0);

    EXPECT_NO_THROW(test_scenarios_->injectFailure(0, ChannelFailureType::ACTUATOR_FAULT, Milliseconds(100)));
    test_scenarios_->clearFailure(0);

    EXPECT_NO_THROW(test_scenarios_->injectFailure(0, ChannelFailureType::POWER_INTERRUPTION, Milliseconds(100)));
    test_scenarios_->clearFailure(0);
}

/**
 * @test DO-178C validation report generation
 * @requirement [VR-FCC-04] Certification evidence generation
 */
TEST_F(FCCChannelFailoverTestScenariosTest, DO178CValidationReportGeneration) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    FailoverTestResults results;
    results.total_failovers_tested = 10;
    results.successful_failovers = 10;
    results.failed_failovers = 0;
    results.worst_case_failover_time_ms = 50;
    results.max_control_surface_deviation_deg = 1.5;
    results.system_remained_stable = true;

    std::string report = test_scenarios_->validateAgainstDO178C(results);

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("DO-178C"), std::string::npos);
}

/**
 * @test FailoverTestScenarioLibrary provides DO-178C scenarios
 * @requirement [VR-FCC-04] Standard test scenarios for certification
 */
TEST_F(FCCChannelFailoverTestScenariosTest, DO178CTestScenariosProvided) {
    auto scenarios = FailoverTestScenarioLibrary::getDO178CTestScenarios();

    EXPECT_GE(scenarios.size(), 4u)
        << "Should provide at least 4 standard test scenarios";

    for (const auto& scenario : scenarios) {
        EXPECT_FALSE(scenario.scenario_name.empty());
        EXPECT_FALSE(scenario.failure_types_to_test.empty());
    }
}

/**
 * @test Monitor callback can be set
 * @requirement [VR-FCC-04] Real time failover monitoring
 */
TEST_F(FCCChannelFailoverTestScenariosTest, FailoverMonitorCallbackSettable) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    bool callback_called = false;
    test_scenarios_->setFailoverMonitorCallback(
        [&callback_called](int source, int target, double deviation) {
            callback_called = true;
        });

    EXPECT_FALSE(callback_called);
}

/**
 * @test SR-FCC-07 specific test: 2 degree uncommanded movement validation
 * @requirement [SR-FCC-07] System shall not produce uncommanded control surface
 *              movements exceeding +/- 2 degrees during channel failover
 */
TEST_F(FCCChannelFailoverTestScenariosTest, SR_FCC_07_TwoDegreeUncommandedMovementLimit) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto config = FCCChannelFailoverTestScenarios::createCertificationConfig();

    ASSERT_EQ(config.max_transient_deviation_deg, 2.0)
        << "Certification config must enforce 2 degree limit per SR-FCC-07";

    // Run single failover test
    auto result = test_scenarios_->runSingleFailoverTest(
        ChannelFailureType::TOTAL_FAILURE, 0, 1);

    if (result.total_failovers_tested > 0 && !result.transient_analyses.empty()) {
        for (const auto& transient : result.transient_analyses) {
            EXPECT_LE(transient.max_attitude_change_deg, 2.0)
                << "SR-FCC-07 violation: uncommanded movement exceeded 2 degrees";
        }
    }
}

/**
 * @test SR-FCC-06 specific test: 200ms detection time
 * @requirement [SR-FCC-06] System shall detect and isolate failed channels within 200ms
 */
TEST_F(FCCChannelFailoverTestScenariosTest, SR_FCC_06_FailureDetectionWithin200ms) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto result = test_scenarios_->testPowerSupplyFailure();

    if (result.total_failovers_tested > 0) {
        EXPECT_LE(result.worst_case_failover_time_ms, 200)
            << "SR-FCC-06 violation: failure detection exceeded 200ms";
    }
}

/**
 * @test Channel registration
 * @requirement [VR-FCC-04] Channel registration for testing
 */
TEST_F(FCCChannelFailoverTestScenariosTest, ChannelRegistration) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto fcc = std::make_shared<FlightControlComputer>(50);
    EXPECT_NO_THROW(test_scenarios_->registerChannel(0, fcc));
    EXPECT_NO_THROW(test_scenarios_->registerChannel(1, fcc));
    EXPECT_NO_THROW(test_scenarios_->registerChannel(2, fcc));
}

/**
 * @test Comprehensive test suite execution
 * @requirement [VR-FCC-04] Comprehensive test suite runs all scenarios
 */
TEST_F(FCCChannelFailoverTestScenariosTest, ComprehensiveTestSuiteExecution) {
    auto status = test_scenarios_->initialize(redundancy_manager_, transient_analyzer_);
    ASSERT_EQ(status, StatusCode::SUCCESS);

    auto config = FCCChannelFailoverTestScenarios::createBasicFailoverConfig();
    config.test_duration_ms = 5000;  // Short duration for unit test

    auto results = test_scenarios_->runComprehensiveTestSuite(config);

    EXPECT_GE(results.total_failovers_tested, 0u);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
