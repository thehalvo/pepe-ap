#include "hil_comprehensive_certification_framework.h"
#include "hil_test_framework.h"
#include "mock_hardware_interfaces.h"
#include "aircraft_dynamics_model.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "data_fusion.h"
#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>

using namespace ap;
using namespace ap::test;

/**
 * @brief Integration tests for HIL Comprehensive Certification Framework
 *
 * These tests verify the integration of:
 * - HIL test framework with real-time fault constraint validation
 * - Automated timing bound verification report generation
 * - DO-178C certification compliance testing
 */
class HILComprehensiveCertificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize comprehensive certification framework
        framework_ = std::make_unique<HILComprehensiveCertificationFramework>();

        // Configure for testing
        ComprehensiveCertificationConfig config;
        config.hil_config = HILTestUtils::createCertificationTestConfig();
        config.hil_config.max_test_duration_sec = 10.0; // Short duration for tests
        config.hil_config.update_frequency_hz = 50.0;
        config.enable_fault_constraint_validation = true;
        config.enable_automated_fault_injection = true;
        config.generate_timing_verification_reports = true;
        config.generate_certification_evidence_package = true;
        config.certification_output_directory = "test_certification_output";

        ASSERT_EQ(StatusCode::SUCCESS, framework_->initialize(config));

        // Initialize HIL test framework
        hil_framework_ = std::make_shared<HILTestFramework>();
        ASSERT_TRUE(hil_framework_->initialize(config.hil_config));

        // Setup mock components
        setupMockComponents();

        // Set HIL framework
        framework_->setHILFramework(hil_framework_);
    }

    void TearDown() override {
        framework_.reset();
        hil_framework_.reset();
    }

    void setupMockComponents() {
        // Create mock FCC
        auto mock_fcc = std::make_shared<MockFlightControlComputer>();
        mock_fcc->setExecutionTime(15.0); // 15ms nominal
        hil_framework_->addFlightControlComputer(mock_fcc);

        // Create mock autopilot
        auto mock_afd = std::make_shared<MockAutopilotFlightDirector>();
        hil_framework_->addAutopilotFlightDirector(mock_afd);

        // Create mock FEP
        auto mock_fep = std::make_shared<MockFlightEnvelopeProtection>();
        mock_fep->setResponseTime(150.0); // 150ms nominal
        hil_framework_->addFlightEnvelopeProtection(mock_fep);

        // Create mock stall protection
        auto mock_sps = std::make_shared<MockStallProtectionSystem>();
        hil_framework_->addStallProtectionSystem(mock_sps);

        // Create mock data fusion
        auto mock_dfm = std::make_shared<MockDataFusionManager>();
        hil_framework_->addDataFusionManager(mock_dfm);

        // Create mock aircraft model
        auto aircraft_model = std::make_shared<MockAircraftDynamicsModel>();
        hil_framework_->setAircraftDynamicsModel(aircraft_model);

        // Add mock sensors
        std::vector<std::shared_ptr<AirDataSensor>> air_sensors;
        air_sensors.push_back(std::make_shared<MockAirDataSensor>());
        hil_framework_->addAirDataSensors(air_sensors);

        std::vector<std::shared_ptr<InertialSensor>> inertial_sensors;
        inertial_sensors.push_back(std::make_shared<MockInertialSensor>());
        hil_framework_->addInertialSensors(inertial_sensors);
    }

    std::unique_ptr<HILComprehensiveCertificationFramework> framework_;
    std::shared_ptr<HILTestFramework> hil_framework_;
};

/**
 * @brief Test basic certification scenario execution
 */
TEST_F(HILComprehensiveCertificationTest, BasicCertificationScenario) {
    // Create simple certification scenario
    CertificationTestScenario scenario;
    scenario.base_scenario.name = "Basic Timing Test";
    scenario.base_scenario.description = "Verify basic timing requirements";
    scenario.base_scenario.config = HILTestUtils::createStandardTestConfig();
    scenario.base_scenario.config.max_test_duration_sec = 5.0;

    // Add timing requirements
    TimingRequirement fcc_req;
    fcc_req.requirement_id = "TEST-FCC-001";
    fcc_req.description = "FCC cycle time";
    fcc_req.function_scope = "FlightControlComputer";
    fcc_req.bound_ms = 20.0;
    fcc_req.requirement_type = "execution_time";
    fcc_req.dal_level = DesignAssuranceLevel::LEVEL_A;
    fcc_req.is_hard_realtime = true;
    scenario.timing_requirements.push_back(fcc_req);

    // Run scenario
    auto results = framework_->runCertificationScenario(scenario);

    // Verify results
    EXPECT_TRUE(results.hil_results.test_passed);
    EXPECT_GT(results.hil_results.total_cycles, 0);
    EXPECT_LE(results.hil_results.max_fcc_execution_time_ms, 20.0);
    EXPECT_TRUE(results.all_timing_requirements_met);
}

/**
 * @brief Test FCC fault tolerance certification
 */
TEST_F(HILComprehensiveCertificationTest, FCCFaultToleranceTest) {
    // Run FCC fault tolerance tests
    auto results = framework_->runFCCFaultToleranceTests();

    // Verify FCC maintained timing under faults
    EXPECT_TRUE(results.hil_results.test_passed);
    EXPECT_EQ(0, results.hil_results.fcc_timing_violations);

    // Verify fault timing constraints
    EXPECT_TRUE(results.all_fault_constraints_met);
    EXPECT_TRUE(results.fault_timing_health.systemHealthy);

    // Check for channel failure handling
    bool channel_failure_tested = false;
    for (const auto& [fault, metrics] : results.fault_timing_metrics) {
        if (fault == RealTimeFaultConstraintValidation::FaultCondition::CHANNEL_FAILURE) {
            channel_failure_tested = true;
            // FCC should maintain < 26ms under channel failure (30% degradation)
            EXPECT_LE(metrics.at("FCC"), 26.0);
        }
    }
    EXPECT_TRUE(channel_failure_tested);
}

/**
 * @brief Test sensor failure timing validation
 */
TEST_F(HILComprehensiveCertificationTest, SensorFailureTimingTest) {
    // Run sensor failure timing tests
    auto results = framework_->runSensorFailureTimingTests();

    // Verify basic test execution
    EXPECT_TRUE(results.hil_results.test_passed);
    EXPECT_EQ(0, results.hil_results.sensor_timing_violations);

    // Verify sensor pipeline maintained timing
    EXPECT_LE(results.hil_results.max_sensor_pipeline_latency_ms, 50.0);

    // Check fault timing health
    EXPECT_TRUE(results.fault_timing_health.faultRecoveryCapable);
}

/**
 * @brief Test FEP fault response certification
 */
TEST_F(HILComprehensiveCertificationTest, FEPFaultResponseTest) {
    // Run FEP fault response tests
    auto results = framework_->runFEPFaultResponseTests();

    // Verify FEP response time under faults
    EXPECT_TRUE(results.hil_results.test_passed);
    EXPECT_EQ(0, results.hil_results.fep_timing_violations);

    // FEP should respond within 200ms nominally
    EXPECT_LE(results.hil_results.max_fep_response_time_ms, 200.0);

    // Check processing overload handling
    bool overload_tested = false;
    for (const auto& [fault, metrics] : results.fault_timing_metrics) {
        if (fault == RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD) {
            overload_tested = true;
            // FEP should maintain < 300ms under overload (50% degradation)
            EXPECT_LE(metrics.at("FEP"), 300.0);
        }
    }
    EXPECT_TRUE(overload_tested);
}

/**
 * @brief Test multiple simultaneous faults
 */
TEST_F(HILComprehensiveCertificationTest, MultipleFaultTest) {
    // Run multiple fault tests
    auto results = framework_->runMultipleFaultTests();

    // System should handle multiple faults
    EXPECT_TRUE(results.hil_results.test_passed);

    // Check for cascading failure detection
    bool multiple_faults_detected = false;
    for (const auto& violation : results.fault_violations) {
        if (violation.cascadingFailure) {
            multiple_faults_detected = true;
        }
    }

    // Expect some degradation under multiple faults
    if (!results.fault_violations.empty()) {
        EXPECT_TRUE(multiple_faults_detected);
    }
}

/**
 * @brief Test timing boundary conditions
 */
TEST_F(HILComprehensiveCertificationTest, TimingBoundaryTest) {
    // Run timing boundary tests
    auto results = framework_->runTimingBoundaryTests();

    // Verify operation at timing boundaries
    EXPECT_TRUE(results.hil_results.test_passed);

    // Check margins are positive but small
    for (const auto& timing_result : results.timing_results) {
        if (timing_result.meets_requirement) {
            EXPECT_GE(timing_result.margin_percent, 0.0);
            EXPECT_LE(timing_result.margin_percent, 20.0); // Should be close to limits
        }
    }
}

/**
 * @brief Test CPU overload conditions
 */
TEST_F(HILComprehensiveCertificationTest, CPUOverloadTest) {
    // Run CPU overload tests
    auto results = framework_->runCPUOverloadTests();

    // Verify CPU utilization constraints
    EXPECT_TRUE(results.hil_results.test_passed);
    EXPECT_LE(results.hil_results.max_cpu_utilization_percent, 70.0); // DO-178C requirement

    // Check for CPU utilization violations
    EXPECT_EQ(0, results.hil_results.cpu_utilization_violations);
}

/**
 * @brief Test automated timing bound verification report generation
 */
TEST_F(HILComprehensiveCertificationTest, AutomatedTimingReportGeneration) {
    // Create test results
    HILTestResults hil_results;
    hil_results.test_passed = true;
    hil_results.max_fcc_execution_time_ms = 18.5;
    hil_results.avg_fcc_execution_time_ms = 15.2;
    hil_results.max_sensor_pipeline_latency_ms = 45.0;
    hil_results.avg_sensor_pipeline_latency_ms = 40.0;
    hil_results.max_fep_response_time_ms = 180.0;
    hil_results.avg_fep_response_time_ms = 160.0;

    // Create fault timing health
    RealTimeFaultConstraintValidation::FaultTimingHealth fault_health;
    fault_health.systemHealthy = true;
    fault_health.faultRecoveryCapable = true;
    fault_health.overallComplianceRate = 0.98;

    // Create timing verification results
    std::vector<TimingVerificationResult> timing_results;
    TimingVerificationResult fcc_result;
    fcc_result.requirement_id = "TIM-FCC-001";
    fcc_result.function_name = "FlightControlComputer::update";
    fcc_result.measured_wcet_ms = 18.5;
    fcc_result.analytical_wcet_ms = 18.0;
    fcc_result.requirement_bound_ms = 20.0;
    fcc_result.meets_requirement = true;
    fcc_result.margin_percent = 7.5;
    timing_results.push_back(fcc_result);

    // Generate report
    AutomatedTimingBoundVerificationReporter reporter;
    auto report = reporter.generateReport(
        "Integration Test",
        hil_results,
        fault_health,
        timing_results);

    // Verify report contents
    EXPECT_EQ("Integration Test", report.test_name);
    EXPECT_TRUE(report.all_bounds_verified);
    EXPECT_TRUE(report.fault_tolerance_verified);
    EXPECT_TRUE(report.failed_verifications.empty());

    // Verify bound verifications
    EXPECT_GE(report.bound_verifications.size(), 3); // FCC, Sensor, FEP
    for (const auto& verification : report.bound_verifications) {
        EXPECT_TRUE(verification.bound_met);
        EXPECT_GT(verification.safety_margin_percent, 0.0);
    }

    // Verify timing statistics
    EXPECT_FALSE(report.timing_statistics.empty());
    EXPECT_TRUE(report.timing_statistics.find("FCC") != report.timing_statistics.end());

    // Generate HTML report
    std::string html_file = "test_timing_report.html";
    EXPECT_TRUE(reporter.generateHTMLReport(report, html_file));

    // Generate JSON report
    std::string json_file = "test_timing_report.json";
    EXPECT_TRUE(reporter.generateJSONReport(report, json_file));
}

/**
 * @brief Test full DO-178C certification suite
 */
TEST_F(HILComprehensiveCertificationTest, DO178CCertificationSuite) {
    // Run abbreviated DO-178C DAL A certification suite
    // Note: Using a custom config with shorter test durations for unit testing
    ComprehensiveCertificationConfig test_config;
    test_config.hil_config = HILTestUtils::createCertificationTestConfig();
    test_config.hil_config.max_test_duration_sec = 2.0; // Very short for testing
    test_config.enable_fault_constraint_validation = true;
    test_config.generate_certification_evidence_package = true;
    test_config.certification_output_directory = "test_do178c_output";

    ASSERT_EQ(StatusCode::SUCCESS, framework_->initialize(test_config));

    // Run just a subset of tests for verification
    auto fcc_results = framework_->runFCCFaultToleranceTests();
    EXPECT_TRUE(fcc_results.hil_results.test_passed);

    auto sensor_results = framework_->runSensorFailureTimingTests();
    EXPECT_TRUE(sensor_results.hil_results.test_passed);

    // Aggregate results
    ComprehensiveTestResults aggregated;
    aggregated.hil_results = fcc_results.hil_results;
    aggregated.fault_timing_health = RealTimeFaultConstraintValidation::getInstance()
        .getFaultTimingHealth();
    aggregated.timing_summary = framework_->getTimingReporter().calculateVerificationSummary();

    // Generate certification package
    EXPECT_EQ(StatusCode::SUCCESS,
        framework_->generateCertificationPackage(aggregated, test_config.certification_output_directory));
}

/**
 * @brief Test fault injection controller integration
 */
TEST_F(HILComprehensiveCertificationTest, FaultInjectionControllerTest) {
    auto& fault_controller = framework_->getFaultInjectionController();

    // Register test fault scenario
    RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario scenario;
    scenario.scenarioId = "TEST_FAULT";
    scenario.description = "Test fault injection";
    scenario.faultType = RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE;
    scenario.targetComponent = "TestSensor";
    scenario.duration = std::chrono::seconds(2);
    scenario.startDelay = std::chrono::milliseconds(100);
    scenario.severity = 0.8;

    fault_controller.registerScenario(scenario);

    // Activate scenario
    fault_controller.activateScenario("TEST_FAULT");

    // Wait for fault to be active
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Check fault is active
    EXPECT_TRUE(fault_controller.isFaultActive(
        RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE));
    EXPECT_EQ(0.8, fault_controller.getFaultSeverity(
        RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE));

    // Wait for fault to expire
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // Check fault is no longer active
    EXPECT_FALSE(fault_controller.isFaultActive(
        RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE));
}

/**
 * @brief Test timing violation callbacks
 */
TEST_F(HILComprehensiveCertificationTest, TimingViolationCallbackTest) {
    bool callback_triggered = false;
    RealTimeFaultConstraintValidation::FaultTimingViolation captured_violation;

    // Set timing violation callback
    framework_->setTimingViolationCallback(
        [&callback_triggered, &captured_violation](
            const RealTimeFaultConstraintValidation::FaultTimingViolation& violation) {
            callback_triggered = true;
            captured_violation = violation;
        });

    // Create scenario that will cause timing violation
    CertificationTestScenario scenario;
    scenario.base_scenario.name = "Timing Violation Test";
    scenario.base_scenario.config = HILTestUtils::createStandardTestConfig();
    scenario.base_scenario.config.max_test_duration_sec = 2.0;

    // Set very tight timing requirement that will be violated
    TimingRequirement tight_req;
    tight_req.requirement_id = "TIGHT-REQ-001";
    tight_req.description = "Impossible timing requirement";
    tight_req.function_scope = "FlightControlComputer";
    tight_req.bound_ms = 5.0; // Impossible to meet
    tight_req.requirement_type = "execution_time";
    tight_req.dal_level = DesignAssuranceLevel::LEVEL_A;
    scenario.timing_requirements.push_back(tight_req);

    // Inject fault to cause timing degradation
    RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario fault;
    fault.scenarioId = "TIMING_FAULT";
    fault.faultType = RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD;
    fault.targetComponent = "System";
    fault.duration = std::chrono::seconds(1);
    fault.startDelay = std::chrono::milliseconds(500);
    fault.severity = 0.9;
    scenario.fault_scenarios.push_back(fault);

    // Run scenario
    auto results = framework_->runCertificationScenario(scenario);

    // Verify callback was triggered
    if (!results.fault_violations.empty()) {
        EXPECT_TRUE(callback_triggered);
        EXPECT_EQ(RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD,
                  captured_violation.faultCondition);
    }
}

/**
 * @brief Test certification test suite builder
 */
TEST_F(HILComprehensiveCertificationTest, CertificationTestSuiteBuilder) {
    // Build DAL A test suite
    auto dal_a_suite = CertificationTestSuiteBuilder::buildDALATestSuite();
    EXPECT_GE(dal_a_suite.size(), 7); // Should have at least 7 test scenarios

    // Verify all DAL A tests
    for (const auto& scenario : dal_a_suite) {
        EXPECT_EQ(DevelopmentAssuranceLevel::A, scenario.dal_level);
        EXPECT_FALSE(scenario.timing_requirements.empty());
    }

    // Build DAL B test suite
    auto dal_b_suite = CertificationTestSuiteBuilder::buildDALBTestSuite();
    EXPECT_GE(dal_b_suite.size(), 3); // DAL B has fewer requirements

    // Verify all DAL B tests
    for (const auto& scenario : dal_b_suite) {
        EXPECT_EQ(DevelopmentAssuranceLevel::B, scenario.dal_level);
    }

    // Build fault tolerance test suite
    auto fault_suite = CertificationTestSuiteBuilder::buildFaultToleranceTestSuite();
    EXPECT_FALSE(fault_suite.empty());

    // Verify fault scenarios present
    for (const auto& scenario : fault_suite) {
        EXPECT_FALSE(scenario.fault_scenarios.empty());
    }
}

/**
 * @brief Test real-time monitoring integration
 */
TEST_F(HILComprehensiveCertificationTest, RealTimeMonitoringTest) {
    // Enable real-time monitoring
    framework_->enableRealTimeMonitoring(true);

    std::atomic<int> performance_violations{0};

    // Set performance violation callback
    framework_->setPerformanceViolationCallback(
        [&performance_violations](const std::string& metric, double actual, double limit) {
            performance_violations++;
            EXPECT_GT(actual, limit); // Actual should exceed limit for violation
        });

    // Run a test with potential performance violations
    CertificationTestScenario scenario;
    scenario.base_scenario.name = "Performance Monitoring Test";
    scenario.base_scenario.config = HILTestUtils::createPerformanceTestConfig();
    scenario.base_scenario.config.max_test_duration_sec = 3.0;
    scenario.base_scenario.config.max_altitude_error_ft = 30.0; // Tight tolerance

    auto results = framework_->runCertificationScenario(scenario);

    // If there were performance violations in the test, callback should have been triggered
    if (results.hil_results.max_altitude_error_ft > 30.0) {
        EXPECT_GT(performance_violations.load(), 0);
    }
}

/**
 * @brief Integration test for complete certification workflow
 */
TEST_F(HILComprehensiveCertificationTest, CompleteCertificationWorkflow) {
    // Step 1: Initialize with full configuration
    ComprehensiveCertificationConfig full_config;
    full_config.hil_config = HILTestUtils::createCertificationTestConfig();
    full_config.hil_config.max_test_duration_sec = 5.0;
    full_config.enable_fault_constraint_validation = true;
    full_config.enable_automated_fault_injection = true;
    full_config.generate_timing_verification_reports = true;
    full_config.generate_wcet_analysis_reports = true;
    full_config.generate_compliance_matrix = true;
    full_config.generate_certification_evidence_package = true;
    full_config.validate_dal_a_requirements = true;

    ASSERT_EQ(StatusCode::SUCCESS, framework_->initialize(full_config));

    // Step 2: Run certification scenario with all features
    CertificationTestScenario comprehensive_scenario;
    comprehensive_scenario.base_scenario.name = "Comprehensive Certification Test";
    comprehensive_scenario.base_scenario.config = full_config.hil_config;

    // Add various timing requirements
    auto timing_reqs = AutopilotTimingRequirements::getAllRequirements(
        DevelopmentAssuranceLevel::A);
    comprehensive_scenario.timing_requirements = timing_reqs;

    // Add fault scenarios
    RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario fault1;
    fault1.scenarioId = "COMP_FAULT_1";
    fault1.faultType = RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE;
    fault1.targetComponent = "AirDataSensor";
    fault1.duration = std::chrono::seconds(2);
    fault1.startDelay = std::chrono::seconds(1);
    fault1.severity = 1.0;
    comprehensive_scenario.fault_scenarios.push_back(fault1);

    // Step 3: Execute scenario
    auto results = framework_->runCertificationScenario(comprehensive_scenario);

    // Step 4: Verify comprehensive results
    EXPECT_TRUE(results.hil_results.test_passed);
    EXPECT_FALSE(results.timing_results.empty());
    EXPECT_TRUE(results.fault_timing_health.systemHealthy);

    // Step 5: Validate DO-178C compliance
    bool compliant = framework_->validateDO178CCompliance(results, DevelopmentAssuranceLevel::A);
    EXPECT_TRUE(compliant);

    // Step 6: Generate certification package
    EXPECT_EQ(StatusCode::SUCCESS,
        framework_->generateCertificationPackage(results, "test_cert_package"));
}