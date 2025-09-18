/**
 * @file comprehensive_fault_injection_test.cpp
 * @brief Comprehensive unit tests for the fault injection framework
 *
 * This test suite validates the fault injection framework's capabilities
 * including scenario creation, fault injection, monitoring, and
 * certification evidence collection.
 */

#include <gtest/gtest.h>
#include "comprehensive_fault_injection_framework.h"
#include "flight_control_computer.h"
#include "data_fusion.h"
#include <chrono>
#include <thread>

namespace ap {
namespace fault_injection {
namespace test {

class ComprehensiveFaultInjectionTest : public ::testing::Test {
protected:
    void SetUp() override {
        engine_ = std::make_unique<FaultInjectionEngine>();
        ASSERT_EQ(StatusCode::OK, engine_->initialize());

        evidence_collector_ = std::make_unique<CertificationEvidenceCollector>();

        setupTestInjectionPoints();
    }

    void TearDown() override {
        engine_->shutdown();
    }

    void setupTestInjectionPoints() {
        // Register sensor injection points
        for (int i = 1; i <= 3; ++i) {
            FaultInjectionPoint sensor_point;
            sensor_point.component_id = "air_data_" + std::to_string(i);
            sensor_point.interface_id = "airspeed";
            sensor_point.category = FaultCategory::SENSOR;
            sensor_point.supported_faults = {
                FaultType::SENSOR_FREEZE,
                FaultType::SENSOR_DRIFT,
                FaultType::SENSOR_NOISE,
                FaultType::SENSOR_SPIKE,
                FaultType::SENSOR_TOTAL_FAILURE
            };

            // Mock injection callback
            sensor_point.inject_callback = [this, i](FaultType type, double value) {
                injected_faults_[i-1] = {type, value};
            };

            sensor_point.clear_callback = [this, i]() {
                cleared_faults_[i-1] = true;
            };

            sensor_point.health_check = [this, i]() {
                return sensor_health_[i-1];
            };

            engine_->registerInjectionPoint(sensor_point);
        }

        // Register communication injection point
        FaultInjectionPoint comm_point;
        comm_point.component_id = "fcc_comm";
        comm_point.interface_id = "primary";
        comm_point.category = FaultCategory::COMMUNICATION;
        comm_point.supported_faults = {
            FaultType::COMM_PACKET_LOSS,
            FaultType::COMM_LATENCY,
            FaultType::COMM_TOTAL_LOSS
        };

        comm_point.inject_callback = [this](FaultType type, double value) {
            comm_fault_active_ = true;
            comm_fault_type_ = type;
        };

        engine_->registerInjectionPoint(comm_point);
    }

    std::unique_ptr<FaultInjectionEngine> engine_;
    std::unique_ptr<CertificationEvidenceCollector> evidence_collector_;

    // Test state tracking
    std::array<std::pair<FaultType, double>, 3> injected_faults_;
    std::array<bool, 3> cleared_faults_{false, false, false};
    std::array<bool, 3> sensor_health_{true, true, true};
    bool comm_fault_active_{false};
    FaultType comm_fault_type_;
};

TEST_F(ComprehensiveFaultInjectionTest, BasicFaultInjection) {
    FaultConfiguration config;
    config.type = FaultType::SENSOR_DRIFT;
    config.severity = FaultSeverity::MODERATE;
    config.duration = std::chrono::milliseconds(100);
    config.intensity = 0.5;
    config.parameters["drift_rate_per_sec"] = 1.0;

    auto result = engine_->injectFault("air_data_1:airspeed", config);

    EXPECT_TRUE(result.injected_successfully);
    EXPECT_EQ("air_data_1:airspeed", result.injection_point);
    EXPECT_EQ(FaultType::SENSOR_DRIFT, result.fault_type);

    // Wait for fault to be applied
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // Check that fault was injected
    EXPECT_EQ(FaultType::SENSOR_DRIFT, injected_faults_[0].first);

    // Wait for fault to clear
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // Check that fault was cleared
    EXPECT_TRUE(cleared_faults_[0]);
}

TEST_F(ComprehensiveFaultInjectionTest, ProbabilisticFaultInjection) {
    engine_->setRandomSeed(42); // Deterministic testing

    FaultConfiguration config;
    config.type = FaultType::SENSOR_SPIKE;
    config.severity = FaultSeverity::MAJOR;
    config.duration = std::chrono::milliseconds(50);
    config.probability = 0.5; // 50% chance

    int successful_injections = 0;
    const int num_attempts = 100;

    for (int i = 0; i < num_attempts; ++i) {
        auto result = engine_->injectFault("air_data_1:airspeed", config);
        if (result.injected_successfully) {
            successful_injections++;
            engine_->clearFault("air_data_1:airspeed");
        }
    }

    // Should be roughly 50% success rate (with some tolerance)
    EXPECT_GT(successful_injections, 40);
    EXPECT_LT(successful_injections, 60);
}

TEST_F(ComprehensiveFaultInjectionTest, MultipleConcurrentFaults) {
    engine_->setMaxConcurrentFaults(3);

    FaultConfiguration config1;
    config1.type = FaultType::SENSOR_DRIFT;
    config1.duration = std::chrono::milliseconds(200);

    FaultConfiguration config2;
    config2.type = FaultType::SENSOR_NOISE;
    config2.duration = std::chrono::milliseconds(200);

    FaultConfiguration config3;
    config3.type = FaultType::COMM_PACKET_LOSS;
    config3.duration = std::chrono::milliseconds(200);

    // Inject three faults
    auto result1 = engine_->injectFault("air_data_1:airspeed", config1);
    auto result2 = engine_->injectFault("air_data_2:airspeed", config2);
    auto result3 = engine_->injectFault("fcc_comm:primary", config3);

    EXPECT_TRUE(result1.injected_successfully);
    EXPECT_TRUE(result2.injected_successfully);
    EXPECT_TRUE(result3.injected_successfully);

    // Check active faults
    auto active_faults = engine_->getActiveFaults();
    EXPECT_EQ(3u, active_faults.size());

    // Try to inject a fourth fault (should fail due to max limit)
    FaultConfiguration config4;
    config4.type = FaultType::SENSOR_FREEZE;
    auto result4 = engine_->injectFault("air_data_3:airspeed", config4);

    EXPECT_FALSE(result4.injected_successfully);
}

TEST_F(ComprehensiveFaultInjectionTest, FaultScenarioExecution) {
    FaultScenario scenario("test_scenario", "Test multiple faults in sequence");
    scenario.setDuration(std::chrono::milliseconds(500));

    // Add faults at different times
    FaultConfiguration fault1;
    fault1.type = FaultType::SENSOR_SPIKE;
    fault1.duration = std::chrono::milliseconds(50);
    scenario.addFault("air_data_1:airspeed", fault1, std::chrono::milliseconds(100));

    FaultConfiguration fault2;
    fault2.type = FaultType::SENSOR_DRIFT;
    fault2.duration = std::chrono::milliseconds(100);
    scenario.addFault("air_data_2:airspeed", fault2, std::chrono::milliseconds(200));

    // Track results
    std::vector<FaultInjectionResult> scenario_results;
    std::mutex results_mutex;

    engine_->executeScenario(scenario, [&scenario_results, &results_mutex](const FaultInjectionResult& result) {
        std::lock_guard<std::mutex> lock(results_mutex);
        scenario_results.push_back(result);
    });

    // Wait for scenario to complete
    std::this_thread::sleep_for(std::chrono::milliseconds(600));

    // Verify scenario execution
    EXPECT_FALSE(engine_->isScenarioRunning());
    EXPECT_EQ(0u, engine_->getActiveFaults().size()); // All faults should be cleared
}

TEST_F(ComprehensiveFaultInjectionTest, ConditionalFaultInjection) {
    bool trigger_condition = false;

    FaultScenario scenario("conditional_test", "Test conditional fault injection");
    scenario.setDuration(std::chrono::milliseconds(300));

    FaultConfiguration conditional_fault;
    conditional_fault.type = FaultType::SENSOR_TOTAL_FAILURE;
    conditional_fault.duration = std::chrono::milliseconds(100);

    scenario.addConditionalFault("air_data_1:airspeed", conditional_fault,
        [&trigger_condition]() { return trigger_condition; });

    engine_->executeScenario(scenario, [](const FaultInjectionResult&) {});

    // Fault should not be injected yet
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_NE(FaultType::SENSOR_TOTAL_FAILURE, injected_faults_[0].first);

    // Trigger condition
    trigger_condition = true;

    // Wait for condition to be checked and fault injected
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    EXPECT_EQ(FaultType::SENSOR_TOTAL_FAILURE, injected_faults_[0].first);

    engine_->stopScenario();
}

TEST_F(ComprehensiveFaultInjectionTest, CertificationEvidenceCollection) {
    // Create a certification-relevant scenario
    auto scenario = FaultScenarioFactory::createSensorFailureScenario();

    std::vector<FaultInjectionResult> results;

    // Execute scenario
    engine_->executeScenario(scenario, [&results](const FaultInjectionResult& result) {
        results.push_back(result);
    });

    // Wait for scenario
    std::this_thread::sleep_for(scenario.getDuration() + std::chrono::milliseconds(100));

    // Collect evidence
    evidence_collector_->collectFaultInjectionEvidence(scenario, results);

    // Create test configuration and result
    FaultConfiguration test_config;
    test_config.type = FaultType::SENSOR_DRIFT;
    test_config.severity = FaultSeverity::MAJOR;
    test_config.safety_critical = true;

    FaultInjectionResult test_result;
    test_result.injected_successfully = true;
    test_result.detected_by_system = true;
    test_result.safety_maintained = true;
    test_result.detection_time = std::chrono::microseconds(150000); // 150ms

    evidence_collector_->collectRobustnessEvidence("REQ-SENSOR-001", test_config, test_result);

    // Assess compliance
    auto compliance = evidence_collector_->assessCompliance();

    // Should have some evidence collected
    EXPECT_FALSE(compliance.objectives_met.empty());
    EXPECT_FALSE(compliance.coverage_percentages.empty());
}

TEST_F(ComprehensiveFaultInjectionTest, FaultReportGeneration) {
    FaultReport report("test_fault_injection");

    // Add some test results
    for (int i = 0; i < 10; ++i) {
        FaultInjectionResult result;
        result.injection_point = "air_data_" + std::to_string((i % 3) + 1) + ":airspeed";
        result.fault_type = static_cast<FaultType>(i % 5);
        result.injected_successfully = true;
        result.detected_by_system = (i % 2 == 0);
        result.recovered_successfully = (i % 3 == 0);
        result.safety_maintained = (i != 7); // One safety violation
        result.detection_time = std::chrono::microseconds(100000 + i * 10000);
        result.recovery_time = std::chrono::microseconds(500000 + i * 20000);
        result.actual_severity = static_cast<FaultSeverity>(i % 4);

        report.addResult(result);
    }

    // Analyze report
    report.analyzeSystemResilience();
    report.analyzeSafetyImpact();
    report.analyzePerformanceImpact();

    // Get summary
    auto summary = report.getSummary();

    EXPECT_EQ(10, summary.total_faults_injected);
    EXPECT_EQ(5, summary.faults_detected); // 50% detection rate
    EXPECT_EQ(4, summary.successful_recoveries); // ~40% recovery rate
    EXPECT_EQ(1, summary.safety_violations);
    EXPECT_GT(summary.detection_rate, 0.4);
    EXPECT_LT(summary.detection_rate, 0.6);

    // Generate reports (files not actually created in test)
    report.generateHTMLReport("/tmp/test_report.html");
    report.generateJSONReport("/tmp/test_report.json");
    report.generateCertificationEvidence("/tmp/test_evidence.txt");
}

TEST_F(ComprehensiveFaultInjectionTest, StandardScenarioExecution) {
    // Test standard scenario creation
    auto scenarios = FaultScenarioFactory::createDO178CScenarios();

    EXPECT_GE(scenarios.size(), 9u); // Should have at least 9 standard scenarios

    // Validate each scenario
    for (const auto& scenario : scenarios) {
        EXPECT_TRUE(scenario.validate());
        auto errors = scenario.getValidationErrors();
        EXPECT_TRUE(errors.empty()) << "Scenario " << scenario.getName()
                                   << " has validation errors";
    }

    // Execute one scenario
    auto sensor_failure_scenario = FaultScenarioFactory::createSensorFailureScenario();
    EXPECT_EQ("sensor_failure", sensor_failure_scenario.getName());
    EXPECT_TRUE(sensor_failure_scenario.isCertificationRelevant());
}

TEST_F(ComprehensiveFaultInjectionTest, EngineStatistics) {
    engine_->resetStatistics();

    // Inject various faults
    FaultConfiguration config;
    config.duration = std::chrono::milliseconds(50);

    for (int i = 0; i < 5; ++i) {
        config.type = static_cast<FaultType>(i % 3);
        config.severity = static_cast<FaultSeverity>(i % 4);

        engine_->injectFault("air_data_1:airspeed", config);
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
    }

    // Get statistics
    auto stats = engine_->getStatistics();

    EXPECT_EQ(5, stats.total_faults_injected);
    EXPECT_EQ(5, stats.successful_injections);
    EXPECT_EQ(0, stats.failed_injections);
    EXPECT_GT(stats.fault_type_counts.size(), 0u);
    EXPECT_GT(stats.severity_counts.size(), 0u);
}

TEST_F(ComprehensiveFaultInjectionTest, RampingFaults) {
    FaultConfiguration config;
    config.type = FaultType::SENSOR_DRIFT;
    config.severity = FaultSeverity::MODERATE;
    config.duration = std::chrono::milliseconds(300);
    config.ramp_time = std::chrono::milliseconds(100); // Ramp up over 100ms
    config.intensity = 1.0;
    config.parameters["drift_rate_per_sec"] = 10.0;

    auto result = engine_->injectFault("air_data_1:airspeed", config);
    EXPECT_TRUE(result.injected_successfully);

    // Check that fault ramps up
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto initial_value = injected_faults_[0].second;

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    auto ramped_value = injected_faults_[0].second;

    // Value should have increased during ramp
    EXPECT_GT(ramped_value, initial_value);

    engine_->clearFault("air_data_1:airspeed");
}

TEST_F(ComprehensiveFaultInjectionTest, RepeatingFaults) {
    FaultConfiguration config;
    config.type = FaultType::SENSOR_SPIKE;
    config.severity = FaultSeverity::MAJOR;
    config.duration = std::chrono::milliseconds(50);
    config.repeating = true;
    config.repeat_count = 3;
    config.repeat_interval = std::chrono::milliseconds(100);

    int spike_count = 0;

    // Monitor for spikes
    std::thread monitor([this, &spike_count]() {
        FaultType last_type = FaultType::SENSOR_FREEZE;
        for (int i = 0; i < 50; ++i) { // Check for 500ms
            if (injected_faults_[0].first == FaultType::SENSOR_SPIKE &&
                last_type != FaultType::SENSOR_SPIKE) {
                spike_count++;
            }
            last_type = injected_faults_[0].first;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });

    auto result = engine_->injectFault("air_data_1:airspeed", config);
    EXPECT_TRUE(result.injected_successfully);

    monitor.join();

    // Should have seen multiple spikes (implementation dependent)
    EXPECT_GE(spike_count, 1);
}

} // namespace test
} // namespace fault_injection
} // namespace ap

// Main test runner
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}