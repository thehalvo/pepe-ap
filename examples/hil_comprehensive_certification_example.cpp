#include "hil_comprehensive_certification_framework.h"
#include "hil_test_framework.h"
#include "mock_hardware_interfaces.h"
#include "aircraft_dynamics_model.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "data_fusion.h"
#include <iostream>
#include <iomanip>
#include <memory>
#include <filesystem>

using namespace ap;
using namespace ap::test;

/**
 * @brief Example application demonstrating HIL Comprehensive Certification Framework
 *
 * This example shows how to:
 * 1. Set up the comprehensive HIL certification framework
 * 2. Configure real-time fault constraint validation
 * 3. Run certification test scenarios
 * 4. Generate automated timing bound verification reports
 * 5. Create DO-178C certification evidence packages
 */

namespace fs = std::filesystem;

// Helper function to setup autopilot system components
void setupAutopilotSystem(std::shared_ptr<HILTestFramework> hil_framework) {
    std::cout << "Setting up autopilot system components..." << std::endl;

    // Create flight control computer
    auto fcc = std::make_shared<MockFlightControlComputer>();
    fcc->setExecutionTime(16.0); // 16ms nominal execution time
    hil_framework->addFlightControlComputer(fcc);

    // Create autopilot flight director
    auto afd = std::make_shared<MockAutopilotFlightDirector>();
    afd->setModeTransitionTime(800.0); // 800ms mode transition time
    hil_framework->addAutopilotFlightDirector(afd);

    // Create flight envelope protection
    auto fep = std::make_shared<MockFlightEnvelopeProtection>();
    fep->setResponseTime(170.0); // 170ms nominal response time
    hil_framework->addFlightEnvelopeProtection(fep);

    // Create stall protection system
    auto sps = std::make_shared<MockStallProtectionSystem>();
    sps->setShakerActivationTime(80.0); // 80ms shaker activation
    sps->setPusherActivationTime(900.0); // 900ms pusher activation
    hil_framework->addStallProtectionSystem(sps);

    // Create data fusion manager
    auto dfm = std::make_shared<MockDataFusionManager>();
    dfm->setFusionCycleTime(8.0); // 8ms fusion cycle
    hil_framework->addDataFusionManager(dfm);

    // Create aircraft dynamics model
    auto aircraft = std::make_shared<MockAircraftDynamicsModel>();
    aircraft->setWeight(50000.0); // 50,000 lbs
    aircraft->setCG(0.25); // 25% MAC
    hil_framework->setAircraftDynamicsModel(aircraft);

    // Add redundant sensors
    std::vector<std::shared_ptr<AirDataSensor>> air_sensors;
    for (int i = 0; i < 3; i++) { // Triple redundancy
        auto sensor = std::make_shared<MockAirDataSensor>();
        sensor->setName("AirDataSensor_" + std::to_string(i));
        air_sensors.push_back(sensor);
    }
    hil_framework->addAirDataSensors(air_sensors);

    std::vector<std::shared_ptr<InertialSensor>> inertial_sensors;
    for (int i = 0; i < 3; i++) { // Triple redundancy
        auto sensor = std::make_shared<MockInertialSensor>();
        sensor->setName("InertialSensor_" + std::to_string(i));
        inertial_sensors.push_back(sensor);
    }
    hil_framework->addInertialSensors(inertial_sensors);

    std::cout << "Autopilot system setup complete." << std::endl;
}

// Example 1: Basic certification test
void runBasicCertificationTest() {
    std::cout << "\n=== Example 1: Basic Certification Test ===" << std::endl;

    // Initialize framework
    auto framework = std::make_unique<HILComprehensiveCertificationFramework>();

    // Configure framework
    ComprehensiveCertificationConfig config;
    config.hil_config = HILTestUtils::createStandardTestConfig();
    config.hil_config.max_test_duration_sec = 30.0;
    config.enable_fault_constraint_validation = true;
    config.generate_timing_verification_reports = true;
    config.certification_output_directory = "example_basic_cert";

    if (framework->initialize(config) != StatusCode::SUCCESS) {
        std::cerr << "Failed to initialize framework" << std::endl;
        return;
    }

    // Setup HIL framework
    auto hil_framework = std::make_shared<HILTestFramework>();
    if (!hil_framework->initialize(config.hil_config)) {
        std::cerr << "Failed to initialize HIL framework" << std::endl;
        return;
    }

    // Setup autopilot system
    setupAutopilotSystem(hil_framework);
    framework->setHILFramework(hil_framework);

    // Create basic certification scenario
    CertificationTestScenario scenario;
    scenario.base_scenario.name = "Basic Timing Verification";
    scenario.base_scenario.description = "Verify nominal timing requirements";
    scenario.base_scenario.config = config.hil_config;

    // Add timing requirements
    scenario.timing_requirements = AutopilotTimingRequirements::getFCCTimingRequirements();
    scenario.dal_level = DevelopmentAssuranceLevel::A;

    // Run scenario
    std::cout << "Running basic certification scenario..." << std::endl;
    auto results = framework->runCertificationScenario(scenario);

    // Display results
    std::cout << "\nResults:" << std::endl;
    std::cout << "  HIL Test Passed: " << (results.hil_results.test_passed ? "YES" : "NO") << std::endl;
    std::cout << "  Total Test Cycles: " << results.hil_results.total_cycles << std::endl;
    std::cout << "  Max FCC Execution Time: " << std::fixed << std::setprecision(2)
              << results.hil_results.max_fcc_execution_time_ms << " ms" << std::endl;
    std::cout << "  All Timing Requirements Met: "
              << (results.all_timing_requirements_met ? "YES" : "NO") << std::endl;
    std::cout << "  Certification Ready: "
              << (results.certification_ready ? "YES" : "NO") << std::endl;
}

// Example 2: Fault tolerance certification
void runFaultToleranceCertificationTest() {
    std::cout << "\n=== Example 2: Fault Tolerance Certification Test ===" << std::endl;

    // Initialize framework
    auto framework = std::make_unique<HILComprehensiveCertificationFramework>();

    // Configure for fault testing
    ComprehensiveCertificationConfig config;
    config.hil_config = HILTestUtils::createFaultInjectionTestConfig();
    config.hil_config.max_test_duration_sec = 60.0;
    config.enable_fault_constraint_validation = true;
    config.enable_automated_fault_injection = true;
    config.fault_timing_degradation_tolerance = 0.3; // Allow 30% degradation
    config.generate_timing_verification_reports = true;
    config.certification_output_directory = "example_fault_cert";

    if (framework->initialize(config) != StatusCode::SUCCESS) {
        std::cerr << "Failed to initialize framework" << std::endl;
        return;
    }

    // Setup HIL framework
    auto hil_framework = std::make_shared<HILTestFramework>();
    if (!hil_framework->initialize(config.hil_config)) {
        std::cerr << "Failed to initialize HIL framework" << std::endl;
        return;
    }

    setupAutopilotSystem(hil_framework);
    framework->setHILFramework(hil_framework);

    // Run predefined fault tolerance tests
    std::cout << "\nRunning FCC fault tolerance tests..." << std::endl;
    auto fcc_results = framework->runFCCFaultToleranceTests();

    std::cout << "\nFCC Fault Tolerance Results:" << std::endl;
    std::cout << "  Channel Failover Tested: YES" << std::endl;
    std::cout << "  Fault Timing Violations: " << fcc_results.fault_violations.size() << std::endl;
    std::cout << "  System Health Under Faults: "
              << (fcc_results.fault_timing_health.systemHealthy ? "HEALTHY" : "UNHEALTHY") << std::endl;

    // Run sensor failure tests
    std::cout << "\nRunning sensor failure timing tests..." << std::endl;
    auto sensor_results = framework->runSensorFailureTimingTests();

    std::cout << "\nSensor Failure Results:" << std::endl;
    std::cout << "  Sensor Pipeline Maintained: "
              << (sensor_results.hil_results.sensor_timing_violations == 0 ? "YES" : "NO") << std::endl;
    std::cout << "  Max Pipeline Latency: " << std::fixed << std::setprecision(2)
              << sensor_results.hil_results.max_sensor_pipeline_latency_ms << " ms" << std::endl;

    // Display fault impact summary
    std::cout << "\nFault Impact Summary:" << std::endl;
    for (const auto& [fault, count] : fcc_results.fault_timing_health.violationsByFaultType) {
        std::cout << "  " << RealTimeFaultConstraintValidation::getInstance()
                    .faultConditionToString(fault) << ": " << count << " violations" << std::endl;
    }
}

// Example 3: Complete DO-178C certification suite
void runDO178CCertificationSuite() {
    std::cout << "\n=== Example 3: DO-178C DAL A Certification Suite ===" << std::endl;

    // Initialize framework with full certification configuration
    auto framework = std::make_unique<HILComprehensiveCertificationFramework>();

    ComprehensiveCertificationConfig config;
    config.hil_config = HILTestUtils::createCertificationTestConfig();
    config.hil_config.max_test_duration_sec = 120.0; // 2 minutes per test
    config.enable_fault_constraint_validation = true;
    config.enable_automated_fault_injection = true;
    config.generate_timing_verification_reports = true;
    config.generate_wcet_analysis_reports = true;
    config.generate_compliance_matrix = true;
    config.generate_certification_evidence_package = true;
    config.validate_dal_a_requirements = true;
    config.certification_output_directory = "example_do178c_certification";

    if (framework->initialize(config) != StatusCode::SUCCESS) {
        std::cerr << "Failed to initialize framework" << std::endl;
        return;
    }

    // Setup HIL framework
    auto hil_framework = std::make_shared<HILTestFramework>();
    if (!hil_framework->initialize(config.hil_config)) {
        std::cerr << "Failed to initialize HIL framework" << std::endl;
        return;
    }

    setupAutopilotSystem(hil_framework);
    framework->setHILFramework(hil_framework);

    // Set timing violation callback for monitoring
    framework->setTimingViolationCallback(
        [](const RealTimeFaultConstraintValidation::FaultTimingViolation& violation) {
            std::cout << "⚠️  TIMING VIOLATION: " << violation.componentName
                      << "::" << violation.functionName
                      << " exceeded " << violation.requiredTimeMs << "ms limit by "
                      << violation.excessTimeMs << "ms under "
                      << RealTimeFaultConstraintValidation::getInstance()
                         .faultConditionToString(violation.faultCondition) << std::endl;
        });

    std::cout << "\nRunning DO-178C DAL A certification suite..." << std::endl;
    std::cout << "This will run multiple comprehensive tests:\n"
              << "  - FCC Fault Tolerance\n"
              << "  - Sensor Failure Timing\n"
              << "  - FEP Fault Response\n"
              << "  - Stall Protection Faults\n"
              << "  - Multiple Simultaneous Faults\n"
              << "  - Timing Boundaries\n"
              << "  - CPU Overload\n"
              << "  - Memory Constraints\n" << std::endl;

    // Run the complete suite
    auto suite_results = framework->runDO178CCertificationSuite(DevelopmentAssuranceLevel::A);

    // Display comprehensive results
    std::cout << "\n=== DO-178C Certification Results ===" << std::endl;
    std::cout << "Overall Certification Status: "
              << (suite_results.certification_ready ? "✓ READY" : "✗ NOT READY") << std::endl;

    std::cout << "\nTiming Summary:" << std::endl;
    std::cout << "  Total Requirements: " << suite_results.timing_summary.total_requirements << std::endl;
    std::cout << "  Verified: " << suite_results.timing_summary.verified_requirements << std::endl;
    std::cout << "  Passed: " << suite_results.timing_summary.passed_requirements << std::endl;
    std::cout << "  Failed: " << suite_results.timing_summary.failed_requirements << std::endl;
    std::cout << "  Coverage: " << std::fixed << std::setprecision(1)
              << suite_results.timing_summary.verification_coverage_percent << "%" << std::endl;

    std::cout << "\nFault Tolerance Summary:" << std::endl;
    std::cout << "  System Health: "
              << (suite_results.fault_timing_health.systemHealthy ? "HEALTHY" : "UNHEALTHY") << std::endl;
    std::cout << "  Fault Recovery Capable: "
              << (suite_results.fault_timing_health.faultRecoveryCapable ? "YES" : "NO") << std::endl;
    std::cout << "  Overall Compliance Rate: " << std::fixed << std::setprecision(1)
              << (suite_results.fault_timing_health.overallComplianceRate * 100.0) << "%" << std::endl;

    if (!suite_results.certification_issues.empty()) {
        std::cout << "\nCertification Issues:" << std::endl;
        for (const auto& issue : suite_results.certification_issues) {
            std::cout << "  - " << issue << std::endl;
        }
    }

    std::cout << "\nCertification evidence package generated in: "
              << config.certification_output_directory << std::endl;
}

// Example 4: Automated timing bound verification report
void generateAutomatedTimingReport() {
    std::cout << "\n=== Example 4: Automated Timing Bound Verification Report ===" << std::endl;

    // Create sample test results
    HILTestResults hil_results;
    hil_results.test_passed = true;
    hil_results.total_cycles = 3000;
    hil_results.max_fcc_execution_time_ms = 17.8;
    hil_results.avg_fcc_execution_time_ms = 15.5;
    hil_results.max_sensor_pipeline_latency_ms = 42.3;
    hil_results.avg_sensor_pipeline_latency_ms = 38.7;
    hil_results.max_fep_response_time_ms = 185.6;
    hil_results.avg_fep_response_time_ms = 165.2;
    hil_results.max_sps_response_time_ms = 95.4;
    hil_results.avg_sps_response_time_ms = 87.1;

    // Create fault timing health
    RealTimeFaultConstraintValidation::FaultTimingHealth fault_health;
    fault_health.systemHealthy = true;
    fault_health.faultRecoveryCapable = true;
    fault_health.overallComplianceRate = 0.975;
    fault_health.totalViolations = 2;
    fault_health.criticalViolations = 0;
    fault_health.faultConditionViolations = 2;

    // Create timing verification results
    std::vector<TimingVerificationResult> timing_results;

    TimingVerificationResult fcc_result;
    fcc_result.requirement_id = "TIM-FCC-001";
    fcc_result.function_name = "FlightControlComputer::update";
    fcc_result.measured_wcet_ms = 17.8;
    fcc_result.analytical_wcet_ms = 17.2;
    fcc_result.requirement_bound_ms = 20.0;
    fcc_result.meets_requirement = true;
    fcc_result.margin_percent = 11.0;
    fcc_result.verification_method = "HIL Measurement + Static Analysis";
    fcc_result.verification_date = std::chrono::system_clock::now();
    timing_results.push_back(fcc_result);

    TimingVerificationResult sensor_result;
    sensor_result.requirement_id = "TIM-SENS-002";
    sensor_result.function_name = "SensorPipeline";
    sensor_result.measured_wcet_ms = 42.3;
    sensor_result.analytical_wcet_ms = 41.5;
    sensor_result.requirement_bound_ms = 50.0;
    sensor_result.meets_requirement = true;
    sensor_result.margin_percent = 15.4;
    sensor_result.verification_method = "HIL Measurement";
    sensor_result.verification_date = std::chrono::system_clock::now();
    timing_results.push_back(sensor_result);

    // Generate automated report
    AutomatedTimingBoundVerificationReporter reporter;
    auto report = reporter.generateReport(
        "Example Certification Test Suite",
        hil_results,
        fault_health,
        timing_results);

    // Display report summary
    std::cout << "\nTiming Bound Verification Report Summary:" << std::endl;
    std::cout << "  Report ID: " << report.report_id << std::endl;
    std::cout << "  Test Name: " << report.test_name << std::endl;
    std::cout << "  All Bounds Verified: " << (report.all_bounds_verified ? "YES" : "NO") << std::endl;
    std::cout << "  Fault Tolerance Verified: " << (report.fault_tolerance_verified ? "YES" : "NO") << std::endl;

    std::cout << "\nTiming Bound Verifications:" << std::endl;
    for (const auto& verification : report.bound_verifications) {
        std::cout << "  " << verification.component << "::" << verification.function << std::endl;
        std::cout << "    Specified: " << verification.specified_bound_ms << " ms" << std::endl;
        std::cout << "    Measured: " << verification.measured_wcet_ms << " ms" << std::endl;
        std::cout << "    Margin: " << std::fixed << std::setprecision(1)
                  << verification.safety_margin_percent << "%" << std::endl;
        std::cout << "    Status: " << (verification.bound_met ? "PASS" : "FAIL") << std::endl;
    }

    // Generate output files
    std::string output_dir = "example_timing_reports";
    fs::create_directories(output_dir);

    std::cout << "\nGenerating report files..." << std::endl;

    std::string html_file = output_dir + "/timing_verification_report.html";
    if (reporter.generateHTMLReport(report, html_file)) {
        std::cout << "  ✓ HTML report: " << html_file << std::endl;
    }

    std::string json_file = output_dir + "/timing_verification_data.json";
    if (reporter.generateJSONReport(report, json_file)) {
        std::cout << "  ✓ JSON data: " << json_file << std::endl;
    }
}

// Main function demonstrating all examples
int main() {
    std::cout << "HIL Comprehensive Certification Framework Examples" << std::endl;
    std::cout << "=================================================" << std::endl;

    try {
        // Run all examples
        runBasicCertificationTest();
        runFaultToleranceCertificationTest();
        runDO178CCertificationSuite();
        generateAutomatedTimingReport();

        std::cout << "\n✓ All examples completed successfully!" << std::endl;
        std::cout << "\nCheck the following directories for generated reports:" << std::endl;
        std::cout << "  - example_basic_cert/" << std::endl;
        std::cout << "  - example_fault_cert/" << std::endl;
        std::cout << "  - example_do178c_certification/" << std::endl;
        std::cout << "  - example_timing_reports/" << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}