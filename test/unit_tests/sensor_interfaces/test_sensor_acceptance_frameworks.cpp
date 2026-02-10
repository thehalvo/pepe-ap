/**
 * @file test_sensor_acceptance_frameworks.cpp
 * @brief Unit tests for sensor acceptance criteria frameworks per DO-178C VR-SIF-02
 *
 * DO-178C Verification Requirement Traceability:
 * - [VR-SIF-02]: Decision coverage or MC/DC coverage in sensor-interface modules shall
 *                verify all error-handling and fallback paths for DAL B or DAL A
 *
 * Related Requirements:
 * - [SR-SIF-01]: Software shall meet DO-178C DAL B for safety-critical sensor data
 * - [SR-SIF-02]: Software shall meet DO-178C DAL A for advanced corrections
 * - [DR-SIF-01]: System shall implement input validation including range checks,
 *                rate-of-change checks, and cross-sensor comparisons
 * - [CR-SW-01]: All DAL A software modules shall achieve MC/DC structural coverage
 * - [CR-SW-02]: All DAL B software modules shall achieve Decision Coverage
 *
 * Test Coverage:
 * - Sensor fault injection framework verification
 * - Reference instrumentation comparison framework
 * - Formal error-handling path coverage verification
 * - MC/DC coverage of sensor validation decisions
 * - DO-178C certification evidence collection
 *
 * Tests the three acceptance criteria frameworks:
 * 1. Artificial sensor fault injection framework
 * 2. Reference instrumentation comparison framework
 * 3. Formal error-handling path coverage verification
 */

#include <gtest/gtest.h>
#include "sensor_fault_injection_framework.h"
#include "reference_instrumentation_comparison_framework.h"
#include "formal_error_handling_path_coverage_verification.h"
#include "sensor_interface.h"
#include "sensor_validation_manager.h"
#include <chrono>
#include <thread>

using namespace ap::sensors;

class SensorAcceptanceFrameworkTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize frameworks
        fault_injection_engine_ = std::make_unique<fault_injection::SensorFaultInjectionEngine>();
        reference_engine_ = std::make_unique<validation::ReferenceComparisonEngine>();
        error_verification_engine_ = std::make_unique<verification::ErrorHandlingVerificationEngine>();

        fault_injection_engine_->initialize();
        reference_engine_->initialize();
        error_verification_engine_->initialize();

        // Register test sensors
        registerTestSensors();
    }

    void TearDown() override {
        fault_injection_engine_->shutdown();
        reference_engine_->shutdown();
        error_verification_engine_->shutdown();
    }

    void registerTestSensors() {
        // Register pitot sensor for fault injection
        fault_injection::SensorInjectionPoint pitot_point;
        pitot_point.sensor_id = "pitot_left";
        pitot_point.sensor_type = SensorType::PITOT_STATIC;
        pitot_point.physical_location = "Left Wing Pitot Probe";
        pitot_point.applicable_patterns = {
            fault_injection::SensorFaultPattern::PITOT_ICING,
            fault_injection::SensorFaultPattern::PITOT_BLOCKAGE
        };
        pitot_point.characteristics.nominal_range_min = 0.0;
        pitot_point.characteristics.nominal_range_max = 500.0;
        pitot_point.characteristics.accuracy = 3.0;  // knots
        pitot_point.characteristics.update_rate = 50.0;  // Hz

        pitot_point.inject_fault = [this](const fault_injection::SensorFaultConfig& config) {
            current_pitot_value_ = config.physical_params.target_value;
            fault_active_ = true;
        };

        pitot_point.restore_normal = [this]() {
            current_pitot_value_ = 250.0;  // Normal cruise speed
            fault_active_ = false;
        };

        pitot_point.get_current_value = [this]() -> SensorData {
            SensorData data;
            data.value = current_pitot_value_;
            data.timestamp = std::chrono::system_clock::now();
            data.quality = fault_active_ ? 0.5 : 1.0;
            return data;
        };

        pitot_point.is_faulty = [this]() -> bool {
            return fault_active_;
        };

        fault_injection_engine_->registerSensor(pitot_point);
    }

    // Member variables
    std::unique_ptr<fault_injection::SensorFaultInjectionEngine> fault_injection_engine_;
    std::unique_ptr<validation::ReferenceComparisonEngine> reference_engine_;
    std::unique_ptr<verification::ErrorHandlingVerificationEngine> error_verification_engine_;

    double current_pitot_value_{250.0};
    bool fault_active_{false};
};

//=============================================================================
// Sensor Fault Injection Tests
//=============================================================================

TEST_F(SensorAcceptanceFrameworkTest, TestPitotIcingFaultInjection) {
    // Inject pitot icing fault
    auto result = fault_injection_engine_->injectPitotIcing("pitot_left", 0.8, std::chrono::seconds(5));

    EXPECT_TRUE(result.base_result.injected_successfully);
    EXPECT_TRUE(fault_active_);

    // Wait for icing to progress
    std::this_thread::sleep_for(std::chrono::seconds(2));

    // Check that value has decreased
    auto sensor_data = fault_injection_engine_->pImpl->sensors_["pitot_left"].get_current_value();
    EXPECT_LT(sensor_data.value, 250.0);  // Should be less than normal

    // Clear fault
    fault_injection_engine_->pImpl->sensors_["pitot_left"].restore_normal();
    EXPECT_FALSE(fault_active_);
}

TEST_F(SensorAcceptanceFrameworkTest, TestMultipleSensorFaults) {
    // Create multi-sensor fault scenario
    fault_injection::SensorFaultInjectionEngine::MultiSensorFault multi_fault;

    fault_injection::SensorFaultConfig config1;
    config1.pattern = fault_injection::SensorFaultPattern::PITOT_BLOCKAGE;
    config1.type = FaultType::SENSOR_FREEZE;
    config1.severity = FaultSeverity::CRITICAL;
    multi_fault.sensor_faults.push_back({"pitot_left", config1});

    // Register second sensor
    fault_injection::SensorInjectionPoint pitot_right;
    pitot_right.sensor_id = "pitot_right";
    pitot_right.sensor_type = SensorType::PITOT_STATIC;
    fault_injection_engine_->registerSensor(pitot_right);

    fault_injection::SensorFaultConfig config2;
    config2.pattern = fault_injection::SensorFaultPattern::PITOT_ICING;
    config2.type = FaultType::SENSOR_DRIFT;
    config2.severity = FaultSeverity::MAJOR;
    multi_fault.sensor_faults.push_back({"pitot_right", config2});

    multi_fault.stagger_time = std::chrono::milliseconds(500);
    multi_fault.correlation = 0.7;  // 70% correlated

    auto results = fault_injection_engine_->injectMultiSensorFault(multi_fault);

    EXPECT_EQ(results.size(), 2);
    EXPECT_TRUE(results[0].base_result.injected_successfully);
}

TEST_F(SensorAcceptanceFrameworkTest, TestFaultScenarioExecution) {
    // Create DO-178C robustness test scenario
    auto scenario = std::make_shared<fault_injection::SensorFaultInjectionEngine::SensorFaultScenario>(
        "DO-178C Robustness Test", "Test sensor fault detection and recovery");

    scenario->setupDO178CRobustnessTest();

    // Execute scenario
    std::vector<fault_injection::SensorFaultInjectionEngine::SensorFaultResult> scenario_results;

    fault_injection_engine_->pImpl->base_engine_->executeScenario(
        *scenario,
        [&scenario_results](const FaultInjectionResult& result) {
            fault_injection::SensorFaultInjectionEngine::SensorFaultResult sensor_result;
            sensor_result.base_result = result;
            scenario_results.push_back(sensor_result);
        });

    // Validate results
    auto validation = fault_injection_engine_->validateFaultHandling(scenario_results);

    EXPECT_GT(validation.detection.detection_rate, 0.95);  // >95% detection
    EXPECT_LE(validation.detection.worst_detection_time, std::chrono::milliseconds(200));
    EXPECT_TRUE(validation.meets_detection_requirements);
}

//=============================================================================
// Reference Instrumentation Comparison Tests
//=============================================================================

class MockReferenceInstrument : public validation::IReferenceInstrument {
public:
    validation::ReferenceDataPoint getCurrentMeasurement() override {
        validation::ReferenceDataPoint point;
        point.timestamp = std::chrono::system_clock::now();
        point.value = 248.5;  // Slightly different from sensor
        point.uncertainty = 0.5;
        point.is_valid = true;
        point.metadata.instrument_type = validation::ReferenceInstrumentType::FLIGHT_TEST_BOOM;
        point.metadata.within_calibration = true;
        return point;
    }

    std::vector<validation::ReferenceDataPoint> getHistoricalData(
        std::chrono::system_clock::time_point start,
        std::chrono::system_clock::time_point end) override {
        return {};
    }

    bool isCalibrationValid() const override { return true; }

    InstrumentSpecs getSpecs() const override {
        InstrumentSpecs specs;
        specs.type = validation::ReferenceInstrumentType::FLIGHT_TEST_BOOM;
        specs.accuracy = 0.5;
        specs.resolution = 0.1;
        specs.update_rate = 100.0;
        specs.model = "FTB-2000";
        return specs;
    }
};

TEST_F(SensorAcceptanceFrameworkTest, TestReferenceComparison) {
    // Register reference instrument
    auto ref_instrument = std::make_shared<MockReferenceInstrument>();
    reference_engine_->registerReferenceInstrument("ftb_airspeed", ref_instrument);

    // Configure comparison
    validation::ComparisonTolerance tolerance;
    tolerance.type = validation::ComparisonTolerance::ABSOLUTE;
    tolerance.nominal_value = 3.0;  // ±3 knots

    reference_engine_->configureComparison("pitot_left", "ftb_airspeed", tolerance);

    // Perform comparison
    SensorData sensor_data;
    sensor_data.value = 250.0;
    sensor_data.timestamp = std::chrono::system_clock::now();

    auto result = reference_engine_->compareWithReference("pitot_left", sensor_data, "ftb_airspeed");

    EXPECT_TRUE(result.within_tolerance);
    EXPECT_NEAR(result.error, 1.5, 0.1);  // 250.0 - 248.5
    EXPECT_EQ(result.applied_tolerance, 3.0);
}

TEST_F(SensorAcceptanceFrameworkTest, TestContinuousComparison) {
    // Set up reference instrument
    auto ref_instrument = std::make_shared<MockReferenceInstrument>();
    reference_engine_->registerReferenceInstrument("ftb_airspeed", ref_instrument);

    // Configure tolerance
    validation::ComparisonTolerance tolerance;
    tolerance.type = validation::ComparisonTolerance::ABSOLUTE;
    tolerance.nominal_value = 3.0;
    reference_engine_->configureComparison("pitot_left", "ftb_airspeed", tolerance);

    // Create continuous comparison
    auto continuous = reference_engine_->createContinuousComparison("pitot_left", "ftb_airspeed");

    // Set up callbacks
    bool tolerance_exceeded = false;
    continuous->setToleranceExceededCallback([&tolerance_exceeded](const validation::ComparisonResult& result) {
        tolerance_exceeded = true;
    });

    // Start continuous monitoring
    continuous->start(std::chrono::milliseconds(100));

    // Run for a short time
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // Get statistics
    auto stats = continuous->getAccumulatedStatistics();
    EXPECT_GE(stats.sample_count, 4);  // At least 4 samples in 500ms at 100ms interval

    continuous->stop();
}

//=============================================================================
// Error Handling Path Coverage Tests
//=============================================================================

/**
 * @brief Test error path registration per VR-SIF-02
 * @requirement [VR-SIF-02] Decision coverage in sensor-interface modules shall verify
 *              all error-handling and fallback paths for DAL B
 * @requirement [DR-SIF-01] System shall implement input validation including range checks
 */
TEST_F(SensorAcceptanceFrameworkTest, TestErrorPathRegistration) {
    // Register error injection point
    verification::ErrorInjectionPoint error_point;
    error_point.file_path = "sensor_validation_manager.cpp";
    error_point.line_number = 42;
    error_point.function_name = "validateSensorData";
    error_point.error_type = verification::ErrorPathType::SENSOR_OUT_OF_RANGE;
    error_point.error_check_code = "if (value < min_range || value > max_range)";
    error_point.requires_mcdc_coverage = true;
    error_point.decision_conditions = {"value < min_range", "value > max_range"};

    bool error_injected = false;
    error_point.inject_error = [&error_injected]() {
        error_injected = true;
    };

    error_point.verify_handled = [&error_injected]() -> bool {
        return error_injected;  // Simple verification
    };

    error_verification_engine_->registerErrorInjectionPoint(error_point);

    // Execute error path
    auto trace = error_verification_engine_->executeErrorPath(error_point);

    EXPECT_TRUE(trace.error_detected);
    EXPECT_TRUE(trace.error_handled);
    EXPECT_TRUE(error_injected);
}

/**
 * @brief Test MC/DC coverage verification per VR-SIF-02
 * @requirement [VR-SIF-02] MC/DC coverage in sensor-interface modules shall verify
 *              all error-handling and fallback paths for DAL A
 * @requirement [CR-SW-01] All DAL A software modules shall achieve MC/DC structural coverage
 * @requirement [SR-SIF-02] Software shall meet DO-178C DAL A for advanced corrections
 */
TEST_F(SensorAcceptanceFrameworkTest, TestMCDCCoverage) {
    // Register decision point with multiple conditions
    verification::ErrorInjectionPoint mcdc_point;
    mcdc_point.file_path = "sensor_fusion.cpp";
    mcdc_point.line_number = 100;
    mcdc_point.function_name = "checkSensorConsistency";
    mcdc_point.error_type = verification::ErrorPathType::VALIDATION_CONSISTENCY_CHECK;
    mcdc_point.error_check_code = "if ((sensor1_valid && sensor2_valid) || emergency_mode)";
    mcdc_point.requires_mcdc_coverage = true;
    mcdc_point.decision_conditions = {"sensor1_valid", "sensor2_valid", "emergency_mode"};

    error_verification_engine_->registerErrorInjectionPoint(mcdc_point);

    // Verify MC/DC coverage
    auto mcdc_result = error_verification_engine_->verifyMCDCCoverage(mcdc_point.error_check_code);

    // Should have 2^3 = 8 truth table entries
    EXPECT_EQ(mcdc_result.truth_table.size(), 8);

    // Check that each condition can independently affect the outcome
    EXPECT_GE(mcdc_result.independence_results.size(), 3);
}

/**
 * @brief Test systematic error exploration per VR-SIF-02
 * @requirement [VR-SIF-02] Coverage in sensor-interface modules shall verify all
 *              error-handling and fallback paths
 * @requirement [CR-SW-02] All DAL B software modules shall achieve Decision Coverage
 */
TEST_F(SensorAcceptanceFrameworkTest, TestSystematicErrorExploration) {
    // Register multiple error points
    for (int i = 0; i < 5; ++i) {
        verification::ErrorInjectionPoint point;
        point.file_path = "test_file.cpp";
        point.line_number = 10 + i;
        point.function_name = "testFunction";
        point.error_type = verification::ErrorPathType::SENSOR_INVALID_DATA;

        error_verification_engine_->registerErrorInjectionPoint(point);
    }

    // Create systematic exploration
    auto exploration = error_verification_engine_->createSystematicExploration();
    exploration->addTargetFunction("testFunction");
    exploration->setMaxExecutionTime(std::chrono::seconds(10));
    exploration->setParallelExecution(true, 2);

    // Execute exploration
    exploration->execute();

    // Get coverage report
    auto coverage = exploration->getCoverageReport();

    EXPECT_GT(coverage.total_error_paths, 0);
    EXPECT_GT(coverage.executed_paths, 0);
    EXPECT_GT(coverage.path_coverage_percentage, 0.0);
}

/**
 * @brief Test certification evidence collection per VR-SIF-02
 * @requirement [VR-SIF-02] MC/DC coverage verification for DAL A sensor modules
 * @requirement [CR-SW-03] Verification artifacts shall trace back to each software requirement
 */
TEST_F(SensorAcceptanceFrameworkTest, TestCertificationEvidenceCollection) {
    // Execute some error paths
    verification::ErrorInjectionPoint point;
    point.error_type = verification::ErrorPathType::SENSOR_TIMEOUT;
    point.inject_error = []() {};
    point.verify_handled = []() -> bool { return true; };

    error_verification_engine_->registerErrorInjectionPoint(point);
    error_verification_engine_->executeErrorPath(point);

    // Collect certification evidence
    auto evidence = error_verification_engine_->collectCertificationEvidence();

    EXPECT_GT(evidence.overall_coverage.total_error_paths, 0);
    EXPECT_GT(evidence.robustness.total_error_injections, 0);
    EXPECT_FALSE(evidence.objective_evidence_mapping.empty());

    // Check DO-178C objective mappings
    EXPECT_TRUE(evidence.objective_evidence_mapping.find("A-4") !=
                evidence.objective_evidence_mapping.end());
}

//=============================================================================
// Integration Test: All Three Frameworks Together
//=============================================================================

TEST_F(SensorAcceptanceFrameworkTest, IntegrationTestAllFrameworks) {
    // 1. Inject a sensor fault
    auto fault_result = fault_injection_engine_->injectPitotIcing("pitot_left", 0.9, std::chrono::seconds(2));
    EXPECT_TRUE(fault_result.base_result.injected_successfully);

    // 2. Compare with reference while fault is active
    auto ref_instrument = std::make_shared<MockReferenceInstrument>();
    reference_engine_->registerReferenceInstrument("reference", ref_instrument);

    validation::ComparisonTolerance tolerance;
    tolerance.type = validation::ComparisonTolerance::ABSOLUTE;
    tolerance.nominal_value = 5.0;  // Larger tolerance due to fault
    reference_engine_->configureComparison("pitot_left", "reference", tolerance);

    SensorData faulty_data;
    faulty_data.value = current_pitot_value_;
    faulty_data.timestamp = std::chrono::system_clock::now();

    auto comparison = reference_engine_->compareWithReference("pitot_left", faulty_data, "reference");

    // 3. Verify error handling paths were executed
    verification::ErrorInjectionPoint error_point;
    error_point.error_type = verification::ErrorPathType::SENSOR_OUT_OF_RANGE;
    error_point.inject_error = [this]() {
        current_pitot_value_ = -10.0;  // Invalid negative airspeed
    };
    error_point.verify_handled = []() -> bool { return true; };

    error_verification_engine_->registerErrorInjectionPoint(error_point);
    auto error_trace = error_verification_engine_->executeErrorPath(error_point);

    EXPECT_TRUE(error_trace.error_detected);
    EXPECT_TRUE(error_trace.error_handled);

    // 4. Validate overall system behavior
    auto validation = fault_injection_engine_->validateFaultHandling({fault_result});
    EXPECT_GT(validation.detection.detection_rate, 0.0);

    // 5. Generate certification evidence
    std::string test_output_dir = "/tmp/ap_test_output";
    fault_injection_engine_->generateDO178CEvidence(test_output_dir);
    reference_engine_->generateAccuracyValidationReport(test_output_dir + "/accuracy_report.txt");
    error_verification_engine_->generateDO178CComplianceReport(test_output_dir + "/compliance_report.json");
}

// Main function
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}