/**
 * @file environmental_qualification_testing_example.cpp
 * @brief Example usage of Environmental Qualification Testing framework
 *
 * This example demonstrates how to use the Environmental Qualification Testing
 * framework to perform DO-160G environmental stress testing and generate
 * certification documentation for autopilot software systems.
 *
 * Certification Standards:
 * - DO-178C: Software environmental qualification
 * - DO-160G: Environmental testing standards
 * - ARP4754A: System-level environmental requirements
 */

#include "environmental_qualification_testing.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "sensor_interfaces_data_fusion.h"
#include "autopilot_flight_director.h"
#include <iostream>
#include <memory>

using namespace ap;

/**
 * @brief Mock autopilot system for environmental testing
 */
class MockAutopilotSystem {
public:
    MockAutopilotSystem() {
        fcc_ = std::make_unique<FlightControlComputer>(50.0);
        afd_ = std::make_unique<AutopilotFlightDirector>();
        sensor_fusion_ = std::make_unique<SensorDataFusion>();

        fcc_->initialize();
        afd_->initialize();
        sensor_fusion_->initialize();

        fcc_->start();
        afd_->start();
    }

    ~MockAutopilotSystem() {
        if (fcc_) fcc_->stop();
        if (afd_) afd_->stop();
    }

    void processUnderEnvironmentalStress(const EnvironmentalTestMeasurement& measurement) {
        // Simulate environmental stress effects on system
        // In real testing, this would feed actual environmental parameters
        // to the autopilot system and monitor its response

        SensorData sensor_data;
        sensor_data.state.airspeed = 150.0;
        sensor_data.state.altitude = measurement.pressure_altitude_ft;
        sensor_data.state.attitude = {0.0, 0.0, 0.0};
        sensor_data.airspeed_valid = true;
        sensor_data.altitude_valid = true;
        sensor_data.attitude_valid = true;

        // Update system
        sensor_fusion_->updateSensorData(sensor_data);
        afd_->update(sensor_data);
        fcc_->updateSensorData(sensor_data);

        // Monitor performance under stress
        performance_data_.cycle_time_ms = fcc_->getLastCycleTime();
        performance_data_.cpu_utilization = fcc_->getCpuUtilization();
        performance_data_.healthy = fcc_->isHealthy();
    }

    struct PerformanceData {
        double cycle_time_ms;
        double cpu_utilization;
        bool healthy;
    };

    const PerformanceData& getPerformanceData() const { return performance_data_; }

private:
    std::unique_ptr<FlightControlComputer> fcc_;
    std::unique_ptr<AutopilotFlightDirector> afd_;
    std::unique_ptr<SensorDataFusion> sensor_fusion_;
    PerformanceData performance_data_;
};

/**
 * @brief Example 1: Single environmental test execution
 */
void example1_single_environmental_test() {
    std::cout << "\n=== Example 1: Single Environmental Test ===\n";

    // Create environmental qualification testing framework
    EnvironmentalQualificationTesting eqt;

    // Configure test suite
    EnvironmentalTestSuiteConfig config;
    config.test_suite_id = "ENV-QUAL-001";
    config.aircraft_type = "Commercial Transport";
    config.system_configuration = "Dual-Channel Autopilot";
    config.software_version = "v2.1.0";
    config.hardware_version = "hw1.5";
    config.generate_certification_package = true;

    eqt.configureTestSuite(config);

    // Create test conditions for temperature stress test
    EnvironmentalTestConditions conditions;
    conditions.category = EnvironmentalTestCategory::TEMPERATURE_ALTITUDE;
    conditions.severity_level = EnvironmentalSeverityLevel::CATEGORY_A;
    conditions.temperature_profile = TemperatureTestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_A);
    conditions.test_facility = "Accredited Environmental Test Lab";
    conditions.test_equipment = "DO-160G Certified Chamber";
    conditions.test_engineer = "John Smith";
    conditions.witness = "Jane Doe (FAA DER)";
    conditions.test_date = std::chrono::system_clock::now();

    // Create system under test
    auto system = std::make_unique<MockAutopilotSystem>();

    // Execute temperature stress test
    std::cout << "Executing temperature stress test...\n";
    auto result = eqt.executeEnvironmentalTest(
        conditions,
        [&system](const EnvironmentalTestMeasurement& measurement) {
            system->processUnderEnvironmentalStress(measurement);
        });

    // Display results
    std::cout << "Test completed:\n";
    std::cout << "  Duration: " << result.duration.count() << " seconds\n";
    std::cout << "  Measurements: " << result.measurements.size() << "\n";
    std::cout << "  Test Passed: " << (result.test_passed ? "YES" : "NO") << "\n";
    std::cout << "  DO-160G Compliant: " << (result.do160g_compliant ? "YES" : "NO") << "\n";
    std::cout << "  DO-178C Compliant: " << (result.do178c_compliant ? "YES" : "NO") << "\n";

    std::cout << "\nPerformance Metrics:\n";
    std::cout << "  Cycle Time: " << result.performance.measured_cycle_time_ms << " ms\n";
    std::cout << "  Max Cycle Time: " << result.performance.max_cycle_time_ms << " ms\n";
    std::cout << "  Functional Errors: " << result.performance.functional_errors << "\n";
    std::cout << "  CPU Utilization: " << result.performance.cpu_utilization_percent << "%\n";
}

/**
 * @brief Example 2: Complete test suite execution
 */
void example2_complete_test_suite() {
    std::cout << "\n=== Example 2: Complete Test Suite ===\n";

    EnvironmentalQualificationTesting eqt;

    // Configure comprehensive test suite
    EnvironmentalTestSuiteConfig config;
    config.test_suite_id = "ENV-QUAL-FULL-001";
    config.aircraft_type = "Commercial Transport";
    config.system_configuration = "Triple-Redundant Autopilot";
    config.software_version = "v3.0.0";
    config.hardware_version = "hw2.0";

    // Test multiple environmental categories
    config.categories_to_test = {
        EnvironmentalTestCategory::TEMPERATURE_ALTITUDE,
        EnvironmentalTestCategory::VIBRATION,
        EnvironmentalTestCategory::HUMIDITY,
        EnvironmentalTestCategory::RADIO_FREQUENCY_SUSCEPTIBILITY
    };

    // Test at multiple severity levels
    config.severity_levels = {
        EnvironmentalSeverityLevel::CATEGORY_A,
        EnvironmentalSeverityLevel::CATEGORY_B
    };

    config.max_acceptable_timing_degradation_percent = 10.0;
    config.max_acceptable_functional_errors = 0;
    config.require_zero_safety_violations = true;
    config.generate_certification_package = true;
    config.certification_authority = "FAA";

    eqt.configureTestSuite(config);

    // Create system under test
    auto system = std::make_unique<MockAutopilotSystem>();

    // Execute complete test suite
    std::cout << "Executing complete environmental test suite...\n";
    auto test_results = eqt.executeTestSuite(
        [&system](const EnvironmentalTestMeasurement& measurement) {
            system->processUnderEnvironmentalStress(measurement);
        });

    // Display summary
    std::cout << "\nTest Suite Results:\n";
    std::cout << "  Total Tests: " << test_results.size() << "\n";

    int passed = 0;
    for (const auto& result : test_results) {
        if (result.test_passed) passed++;
    }

    std::cout << "  Tests Passed: " << passed << "\n";
    std::cout << "  Tests Failed: " << (test_results.size() - passed) << "\n";
    std::cout << "  Pass Rate: " << (100.0 * passed / test_results.size()) << "%\n";

    // Validate compliance
    bool do160g_compliant = eqt.validateDO160GCompliance(test_results);
    bool do178c_compliant = eqt.validateDO178CRequirements(test_results);
    bool arp4754a_compliant = eqt.validateARP4754ARequirements(test_results);

    std::cout << "\nCompliance Status:\n";
    std::cout << "  DO-160G: " << (do160g_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    std::cout << "  DO-178C: " << (do178c_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    std::cout << "  ARP4754A: " << (arp4754a_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

    // Calculate environmental coverage
    double coverage = eqt.calculateEnvironmentalCoverage(test_results);
    std::cout << "\nEnvironmental Coverage: " << coverage << "%\n";
}

/**
 * @brief Example 3: Certification package generation
 */
void example3_certification_package_generation() {
    std::cout << "\n=== Example 3: Certification Package Generation ===\n";

    EnvironmentalQualificationTesting eqt;

    // Configure for certification
    EnvironmentalTestSuiteConfig config;
    config.test_suite_id = "ENV-CERT-001";
    config.aircraft_type = "Regional Jet";
    config.software_version = "v1.5.0";
    config.generate_certification_package = true;
    config.require_witness_signatures = true;
    config.certification_authority = "EASA";

    config.categories_to_test = {
        EnvironmentalTestCategory::TEMPERATURE_ALTITUDE,
        EnvironmentalTestCategory::TEMPERATURE_VARIATION,
        EnvironmentalTestCategory::VIBRATION
    };

    config.severity_levels = {
        EnvironmentalSeverityLevel::CATEGORY_A
    };

    eqt.configureTestSuite(config);

    // Execute tests
    auto system = std::make_unique<MockAutopilotSystem>();
    std::cout << "Executing certification test suite...\n";

    auto test_results = eqt.executeTestSuite(
        [&system](const EnvironmentalTestMeasurement& measurement) {
            system->processUnderEnvironmentalStress(measurement);
        });

    // Generate certification package
    std::cout << "Generating certification evidence package...\n";
    auto cert_package = eqt.generateCertificationPackage(test_results);

    std::cout << "\nCertification Package:\n";
    std::cout << "  Package ID: " << cert_package.package_id << "\n";
    std::cout << "  Total Tests: " << cert_package.total_tests_performed << "\n";
    std::cout << "  Pass Rate: " << cert_package.pass_rate_percent << "%\n";
    std::cout << "  Environmental Coverage: " << cert_package.environmental_coverage_percent << "%\n";
    std::cout << "  Certification Ready: " << (cert_package.certification_ready ? "YES" : "NO") << "\n";

    // Generate certification reports
    std::cout << "\nGenerating certification reports...\n";

    std::string do160g_report = "reports/do160g_compliance_report.txt";
    std::string do178c_report = "reports/do178c_environmental_report.txt";
    std::string arp4754a_report = "reports/arp4754a_environmental_report.txt";
    std::string traceability_matrix = "reports/traceability_matrix.csv";

    bool do160g_generated = eqt.generateDO160GComplianceReport(test_results, do160g_report);
    bool do178c_generated = eqt.generateDO178CEnvironmentalReport(test_results, do178c_report);
    bool arp4754a_generated = eqt.generateARP4754AEnvironmentalReport(test_results, arp4754a_report);
    bool matrix_generated = eqt.generateTraceabilityMatrix(test_results, traceability_matrix);

    std::cout << "  DO-160G Report: " << (do160g_generated ? "Generated" : "Failed") << "\n";
    std::cout << "  DO-178C Report: " << (do178c_generated ? "Generated" : "Failed") << "\n";
    std::cout << "  ARP4754A Report: " << (arp4754a_generated ? "Generated" : "Failed") << "\n";
    std::cout << "  Traceability Matrix: " << (matrix_generated ? "Generated" : "Failed") << "\n";

    // Archive evidence
    std::string archive_path = "archives/certification_evidence";
    bool archived = eqt.archiveCertificationEvidence(cert_package, archive_path);
    std::cout << "  Evidence Archived: " << (archived ? "YES" : "NO") << "\n";

    if (cert_package.certification_ready) {
        std::cout << "\n*** CERTIFICATION PACKAGE COMPLETE ***\n";
        std::cout << "All environmental qualification tests passed.\n";
        std::cout << "System is ready for certification submission.\n";
    } else {
        std::cout << "\n*** CERTIFICATION NOT READY ***\n";
        std::cout << "Open items:\n";
        for (const auto& item : cert_package.open_items) {
            std::cout << "  - " << item << "\n";
        }
    }
}

/**
 * @brief Example 4: Combined environment testing
 */
void example4_combined_environment_testing() {
    std::cout << "\n=== Example 4: Combined Environment Testing ===\n";

    EnvironmentalQualificationTesting eqt;

    // Configure for combined environment testing
    EnvironmentalTestSuiteConfig config;
    config.test_suite_id = "ENV-COMBINED-001";
    config.aircraft_type = "Business Jet";
    config.software_version = "v2.0.0";
    config.test_combined_environments = true;

    // Define combined environment test pairs
    config.combined_test_pairs = {
        {EnvironmentalTestCategory::TEMPERATURE_ALTITUDE, EnvironmentalTestCategory::VIBRATION},
        {EnvironmentalTestCategory::HUMIDITY, EnvironmentalTestCategory::TEMPERATURE_VARIATION}
    };

    eqt.configureTestSuite(config);

    // Create combined environment test conditions
    EnvironmentalTestConditions conditions;
    conditions.category = EnvironmentalTestCategory::COMBINED_ENVIRONMENT;
    conditions.severity_level = EnvironmentalSeverityLevel::CATEGORY_A;
    conditions.combined_temperature_vibration = true;

    conditions.temperature_profile = TemperatureTestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_A);
    conditions.vibration_profile = VibrationTestProfile::createCategory(
        EnvironmentalSeverityLevel::CATEGORY_A);

    conditions.test_facility = "Combined Environment Test Chamber";
    conditions.test_date = std::chrono::system_clock::now();

    // Execute combined environment test
    auto system = std::make_unique<MockAutopilotSystem>();

    std::cout << "Executing combined environment test (Temperature + Vibration)...\n";
    auto result = eqt.executeCombinedEnvironmentTest(
        conditions,
        [&system](const EnvironmentalTestMeasurement& measurement) {
            system->processUnderEnvironmentalStress(measurement);
        });

    std::cout << "\nCombined Environment Test Results:\n";
    std::cout << "  Duration: " << result.duration.count() << " seconds\n";
    std::cout << "  Measurements: " << result.measurements.size() << "\n";
    std::cout << "  Test Passed: " << (result.test_passed ? "YES" : "NO") << "\n";

    // Verify simultaneous stressor application
    int combined_stress_points = 0;
    for (const auto& m : result.measurements) {
        if (m.temperature_c != 0.0 && m.vibration_g_rms > 0.0) {
            combined_stress_points++;
        }
    }

    std::cout << "  Simultaneous Stress Points: " << combined_stress_points << "\n";
    std::cout << "  Performance Acceptable: "
              << (result.performance.performance_acceptable ? "YES" : "NO") << "\n";
}

int main() {
    std::cout << "===========================================\n";
    std::cout << "Environmental Qualification Testing Examples\n";
    std::cout << "===========================================\n";

    try {
        // Run examples
        example1_single_environmental_test();
        example2_complete_test_suite();
        example3_certification_package_generation();
        example4_combined_environment_testing();

        std::cout << "\n===========================================\n";
        std::cout << "All examples completed successfully!\n";
        std::cout << "===========================================\n";

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}
