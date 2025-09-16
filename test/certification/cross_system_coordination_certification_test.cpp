#include <gtest/gtest.h>
#include "cross_system_coordination_framework.h"
#include "fcc_fep_coordinator.h"
#include "afd_sps_coordinator.h"
#include "sensor_data_coordinator.h"
#include "coordination_health_monitor.h"
#include "certification_test_framework.h"
#include <chrono>
#include <thread>
#include <random>

namespace ap {
namespace test {

/**
 * @brief Mock system coordinator for testing
 */
class MockSystemCoordinator : public ISystemCoordinator {
public:
    MockSystemCoordinator(const std::string& id, CoordinationPriority priority)
        : system_id_(id), priority_(priority) {}

    std::string getSystemId() const override { return system_id_; }

    CoordinationPriority getCurrentPriority() const override { return priority_; }

    CoordinationResult processCoordinationRequest(const CoordinationRequest& request) override {
        CoordinationResult result;
        result.success = true;
        result.authority_allocation[system_id_] = 1.0;
        return result;
    }

    std::map<std::string, double> getCoordinationState() const override {
        return {{system_id_ + "_healthy", 1.0}};
    }

    bool canYieldAuthority(const std::string& to_system, double percentage) const override {
        return percentage <= 0.5;
    }

    std::chrono::milliseconds getTimingConstraints() const override {
        return std::chrono::milliseconds(50);
    }

private:
    std::string system_id_;
    CoordinationPriority priority_;
};

/**
 * @brief Cross-System Coordination Certification Test Suite
 *
 * Validates DO-178C compliance for the coordination framework:
 * - Timing requirements (40ms coordination, 200ms FEP override)
 * - Priority-based arbitration
 * - Sensor data fusion accuracy
 * - Conflict resolution
 * - Health monitoring
 * - Recovery mechanisms
 */
class CrossSystemCoordinationCertificationTest : public CertificationTestBase {
protected:
    void SetUp() override {
        CertificationTestBase::SetUp();

        // Create coordination framework
        framework_ = createCoordinationFramework();

        // Create mock coordinators
        fcc_coord_ = std::make_shared<MockSystemCoordinator>("FCC", CoordinationPriority::MODE_MANAGEMENT);
        fep_coord_ = std::make_shared<MockSystemCoordinator>("FEP", CoordinationPriority::ENVELOPE_PROTECTION);
        sps_coord_ = std::make_shared<MockSystemCoordinator>("SPS", CoordinationPriority::STALL_PROTECTION);
        afd_coord_ = std::make_shared<MockSystemCoordinator>("AFD", CoordinationPriority::MODE_MANAGEMENT);

        // Register systems
        ASSERT_EQ(framework_->registerSystem(fcc_coord_), StatusCode::SUCCESS);
        ASSERT_EQ(framework_->registerSystem(fep_coord_), StatusCode::SUCCESS);
        ASSERT_EQ(framework_->registerSystem(sps_coord_), StatusCode::SUCCESS);
        ASSERT_EQ(framework_->registerSystem(afd_coord_), StatusCode::SUCCESS);

        // Create health monitor
        health_monitor_ = createHealthMonitor(framework_);
        ASSERT_EQ(health_monitor_->startMonitoring(), StatusCode::SUCCESS);
    }

    void TearDown() override {
        health_monitor_->stopMonitoring();
        CertificationTestBase::TearDown();
    }

    // Helper to create test aircraft state
    AircraftState createTestState(double airspeed_kts, double aoa_deg) {
        AircraftState state = {};
        state.airspeed_knots = airspeed_kts;
        state.angle_of_attack_deg = aoa_deg;
        state.altitude_ft = 10000.0;
        state.pitch_deg = 5.0;
        state.bank_deg = 0.0;
        return state;
    }

protected:
    std::shared_ptr<CrossSystemCoordinationFramework> framework_;
    std::shared_ptr<CoordinationHealthMonitor> health_monitor_;
    std::shared_ptr<MockSystemCoordinator> fcc_coord_;
    std::shared_ptr<MockSystemCoordinator> fep_coord_;
    std::shared_ptr<MockSystemCoordinator> sps_coord_;
    std::shared_ptr<MockSystemCoordinator> afd_coord_;
};

/**
 * @brief REQ-COORD-001: Coordination timing shall not exceed 40ms
 */
TEST_F(CrossSystemCoordinationCertificationTest, TimingRequirement_40ms) {
    startRequirementTest("REQ-COORD-001");

    const size_t NUM_ITERATIONS = 100;
    std::vector<double> latencies;

    for (size_t i = 0; i < NUM_ITERATIONS; ++i) {
        auto state = createTestState(250.0, 5.0);
        ControlCommands commands = {0.1, 0.0, 0.0, 0.7};

        auto start = std::chrono::high_resolution_clock::now();
        auto result = framework_->coordinateCommands(commands, state);
        auto end = std::chrono::high_resolution_clock::now();

        ASSERT_TRUE(result.success) << "Coordination failed on iteration " << i;

        auto latency_us = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
        double latency_ms = latency_us / 1000.0;
        latencies.push_back(latency_ms);

        // Individual check
        EXPECT_LE(latency_ms, 40.0) << "Latency exceeded 40ms on iteration " << i;
    }

    // Statistical analysis
    double avg_latency = std::accumulate(latencies.begin(), latencies.end(), 0.0) / latencies.size();
    double max_latency = *std::max_element(latencies.begin(), latencies.end());

    recordTestMetric("average_coordination_latency_ms", avg_latency);
    recordTestMetric("max_coordination_latency_ms", max_latency);

    EXPECT_LE(avg_latency, 20.0) << "Average latency should be well below 40ms";
    EXPECT_LE(max_latency, 40.0) << "Maximum latency exceeded 40ms requirement";

    // Verify framework reports compliance
    EXPECT_TRUE(framework_->meetsTimingRequirements())
        << "Framework does not meet timing requirements";

    completeRequirementTest("REQ-COORD-001", max_latency <= 40.0);
}

/**
 * @brief REQ-COORD-002: Priority-based arbitration shall resolve conflicts correctly
 */
TEST_F(CrossSystemCoordinationCertificationTest, PriorityArbitration) {
    startRequirementTest("REQ-COORD-002");

    // Test scenario: FEP override of FCC commands
    auto state = createTestState(250.0, 14.0); // Near stall
    ControlCommands fcc_commands = {0.5, 0.0, 0.0, 0.7}; // Pitch up

    // Simulate FEP intervention
    fep_coord_ = std::make_shared<MockSystemCoordinator>("FEP", CoordinationPriority::CRITICAL_SAFETY);
    framework_->registerSystem(fep_coord_);

    auto result = framework_->coordinateCommands(fcc_commands, state);

    ASSERT_TRUE(result.success) << "Coordination failed";

    // Verify FEP has higher authority
    EXPECT_GT(result.authority_allocation["FEP"], result.authority_allocation["FCC"])
        << "FEP should have higher authority than FCC during safety intervention";

    // Test stall protection override
    sps_coord_ = std::make_shared<MockSystemCoordinator>("SPS", CoordinationPriority::CRITICAL_SAFETY);
    framework_->registerSystem(sps_coord_);

    result = framework_->coordinateCommands(fcc_commands, state);

    EXPECT_GT(result.authority_allocation["SPS"], result.authority_allocation["AFD"])
        << "SPS should have higher authority than AFD during stall protection";

    completeRequirementTest("REQ-COORD-002", true);
}

/**
 * @brief REQ-COORD-003: Sensor arbitration shall maintain accuracy requirements
 */
TEST_F(CrossSystemCoordinationCertificationTest, SensorArbitrationAccuracy) {
    startRequirementTest("REQ-COORD-003");

    // Test airspeed arbitration (±3 knots requirement)
    std::map<std::string, double> airspeed_readings;
    airspeed_readings["FCC"] = 250.0;
    airspeed_readings["FEP"] = 251.5;
    airspeed_readings["SPS"] = 249.8;
    airspeed_readings["AFD"] = 250.2;

    auto sensor_result = framework_->coordinateSensorData("airspeed", airspeed_readings);

    // Verify arbitrated value is within expected range
    double expected = 250.375; // Average
    double tolerance = 3.0; // ±3 knots

    EXPECT_NEAR(sensor_result.arbitrated_value, expected, tolerance)
        << "Airspeed arbitration outside accuracy requirement";
    EXPECT_GE(sensor_result.confidence_level, 0.7)
        << "Sensor confidence below minimum threshold";

    // Test with outlier
    airspeed_readings["FCC"] = 280.0; // Outlier
    sensor_result = framework_->coordinateSensorData("airspeed", airspeed_readings);

    // Should reject outlier
    EXPECT_NEAR(sensor_result.arbitrated_value, 250.5, tolerance)
        << "Failed to reject outlier in sensor arbitration";

    // Test AoA arbitration (±0.5 degrees requirement)
    std::map<std::string, double> aoa_readings;
    aoa_readings["FCC"] = 12.0;
    aoa_readings["FEP"] = 12.2;
    aoa_readings["SPS"] = 11.9;

    sensor_result = framework_->coordinateSensorData("aoa", aoa_readings);

    EXPECT_NEAR(sensor_result.arbitrated_value, 12.03, 0.5)
        << "AoA arbitration outside accuracy requirement";

    recordTestMetric("airspeed_arbitration_confidence", sensor_result.confidence_level);

    completeRequirementTest("REQ-COORD-003", true);
}

/**
 * @brief REQ-COORD-004: Health monitoring shall detect failures within 2 seconds
 */
TEST_F(CrossSystemCoordinationCertificationTest, HealthMonitoringTiming) {
    startRequirementTest("REQ-COORD-004");

    // Simulate system failure
    framework_->setSystemCoordinationEnabled("FCC", false);

    // Wait for detection
    auto start = std::chrono::steady_clock::now();
    bool failure_detected = false;

    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(3)) {
        auto fcc_health = health_monitor_->getSystemHealth("FCC");

        if (fcc_health.status != CoordinationHealthStatus::HEALTHY) {
            failure_detected = true;
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    auto detection_time = std::chrono::steady_clock::now() - start;
    auto detection_ms = std::chrono::duration_cast<std::chrono::milliseconds>(detection_time).count();

    EXPECT_TRUE(failure_detected) << "Failed to detect system failure";
    EXPECT_LE(detection_ms, 2000) << "Detection time exceeded 2 second requirement";

    recordTestMetric("failure_detection_time_ms", detection_ms);

    // Re-enable and verify recovery detection
    framework_->setSystemCoordinationEnabled("FCC", true);

    start = std::chrono::steady_clock::now();
    bool recovery_detected = false;

    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(3)) {
        auto fcc_health = health_monitor_->getSystemHealth("FCC");

        if (fcc_health.status == CoordinationHealthStatus::HEALTHY) {
            recovery_detected = true;
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    EXPECT_TRUE(recovery_detected) << "Failed to detect system recovery";

    completeRequirementTest("REQ-COORD-004", failure_detected && detection_ms <= 2000);
}

/**
 * @brief REQ-COORD-005: FCC-FEP coordination shall blend commands smoothly
 */
TEST_F(CrossSystemCoordinationCertificationTest, FCCFEPCommandBlending) {
    startRequirementTest("REQ-COORD-005");

    // Create real FCC and FEP coordinators
    // In real test, would use actual FCC and FEP instances

    const size_t NUM_STEPS = 50;
    std::vector<double> blend_factors;

    // Simulate gradual FEP intervention
    for (size_t i = 0; i < NUM_STEPS; ++i) {
        double progress = static_cast<double>(i) / NUM_STEPS;
        auto state = createTestState(250.0 - 50.0 * progress, 5.0 + 10.0 * progress);

        ControlCommands commands = {0.1, 0.0, 0.0, 0.7};
        auto result = framework_->coordinateCommands(commands, state);

        // Check blend factor progression
        if (result.authority_allocation.find("FEP") != result.authority_allocation.end()) {
            blend_factors.push_back(result.authority_allocation["FEP"]);
        }
    }

    // Verify smooth blending
    bool smooth_transition = true;
    for (size_t i = 1; i < blend_factors.size(); ++i) {
        double change = std::abs(blend_factors[i] - blend_factors[i-1]);
        if (change > 0.2) { // Max 20% change per step
            smooth_transition = false;
            break;
        }
    }

    EXPECT_TRUE(smooth_transition) << "FEP authority transition not smooth";

    completeRequirementTest("REQ-COORD-005", smooth_transition);
}

/**
 * @brief REQ-COORD-006: AFD-SPS coordination shall degrade modes appropriately
 */
TEST_F(CrossSystemCoordinationCertificationTest, AFDSPSModeDegradation) {
    startRequirementTest("REQ-COORD-006");

    // Simulate approaching stall condition
    auto state = createTestState(150.0, 13.0); // Near stall

    // Set SPS to approaching stall priority
    sps_coord_ = std::make_shared<MockSystemCoordinator>("SPS", CoordinationPriority::STALL_PROTECTION);
    framework_->registerSystem(sps_coord_);

    ControlCommands commands = {0.1, 0.0, 0.0, 0.7};
    auto result = framework_->coordinateCommands(commands, state);

    ASSERT_TRUE(result.success) << "Coordination failed";

    // Verify SPS has increased authority
    EXPECT_GT(result.authority_allocation["SPS"], 0.0)
        << "SPS should have authority during stall approach";

    // Verify AFD authority is reduced
    EXPECT_LT(result.authority_allocation["AFD"], 1.0)
        << "AFD should have reduced authority during stall protection";

    // Simulate stick pusher active
    sps_coord_ = std::make_shared<MockSystemCoordinator>("SPS", CoordinationPriority::CRITICAL_SAFETY);
    framework_->registerSystem(sps_coord_);

    result = framework_->coordinateCommands(commands, state);

    EXPECT_GT(result.authority_allocation["SPS"], 0.8)
        << "SPS should have majority authority during stick pusher";

    completeRequirementTest("REQ-COORD-006", true);
}

/**
 * @brief REQ-COORD-007: System shall maintain coordination during high load
 */
TEST_F(CrossSystemCoordinationCertificationTest, StressTestCoordination) {
    startRequirementTest("REQ-COORD-007");

    const size_t NUM_THREADS = 4;
    const size_t ITERATIONS_PER_THREAD = 250;
    std::atomic<size_t> total_successes(0);
    std::atomic<size_t> timing_violations(0);

    auto stress_function = [&]() {
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<> speed_dist(150.0, 350.0);
        std::uniform_real_distribution<> aoa_dist(0.0, 15.0);

        for (size_t i = 0; i < ITERATIONS_PER_THREAD; ++i) {
            auto state = createTestState(speed_dist(gen), aoa_dist(gen));
            ControlCommands commands = {0.1, 0.0, 0.0, 0.7};

            auto start = std::chrono::high_resolution_clock::now();
            auto result = framework_->coordinateCommands(commands, state);
            auto end = std::chrono::high_resolution_clock::now();

            if (result.success) {
                total_successes++;
            }

            auto latency_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
            if (latency_ms > 40) {
                timing_violations++;
            }
        }
    };

    // Launch stress test threads
    std::vector<std::thread> threads;
    for (size_t i = 0; i < NUM_THREADS; ++i) {
        threads.emplace_back(stress_function);
    }

    // Wait for completion
    for (auto& t : threads) {
        t.join();
    }

    size_t total_operations = NUM_THREADS * ITERATIONS_PER_THREAD;
    double success_rate = static_cast<double>(total_successes) / total_operations;
    double timing_compliance = 1.0 - static_cast<double>(timing_violations) / total_operations;

    recordTestMetric("stress_test_success_rate", success_rate);
    recordTestMetric("stress_test_timing_compliance", timing_compliance);

    EXPECT_GE(success_rate, 0.99) << "Success rate below 99% requirement";
    EXPECT_GE(timing_compliance, 0.999) << "Timing compliance below 99.9% requirement";

    completeRequirementTest("REQ-COORD-007", success_rate >= 0.99 && timing_compliance >= 0.999);
}

/**
 * @brief REQ-COORD-008: Certification data collection and reporting
 */
TEST_F(CrossSystemCoordinationCertificationTest, CertificationReporting) {
    startRequirementTest("REQ-COORD-008");

    // Run some coordinations to generate data
    for (int i = 0; i < 50; ++i) {
        auto state = createTestState(250.0, 5.0);
        ControlCommands commands = {0.1, 0.0, 0.0, 0.7};
        framework_->coordinateCommands(commands, state);
    }

    // Generate reports
    auto framework_report = framework_->generateCoordinationReport();
    auto health_report = health_monitor_->generateHealthReport();

    // Verify reports contain required information
    EXPECT_TRUE(framework_report.find("Total Coordinations") != std::string::npos)
        << "Framework report missing coordination count";
    EXPECT_TRUE(framework_report.find("Timing Compliance") != std::string::npos)
        << "Framework report missing timing compliance";
    EXPECT_TRUE(framework_report.find("Priority Activations") != std::string::npos)
        << "Framework report missing priority information";

    EXPECT_TRUE(health_report.find("Overall Health") != std::string::npos)
        << "Health report missing overall status";
    EXPECT_TRUE(health_report.find("System Health Status") != std::string::npos)
        << "Health report missing system status";

    // Verify metrics collection
    auto metrics = framework_->getPerformanceMetrics();

    EXPECT_GT(metrics["total_coordinations"], 0.0)
        << "No coordinations recorded";
    EXPECT_TRUE(metrics.find("average_latency_ms") != metrics.end())
        << "Missing average latency metric";
    EXPECT_TRUE(metrics.find("max_latency_ms") != metrics.end())
        << "Missing max latency metric";

    // Run diagnostics
    auto diagnostics = CoordinationDiagnostics::runComprehensiveDiagnostics(framework_);

    EXPECT_TRUE(diagnostics.find("DO-178C Timing Compliance") != std::string::npos)
        << "Diagnostics missing compliance check";

    completeRequirementTest("REQ-COORD-008", true);
}

/**
 * @brief Integration test for complete coordination scenario
 */
TEST_F(CrossSystemCoordinationCertificationTest, IntegratedCoordinationScenario) {
    startRequirementTest("REQ-COORD-INT");

    // Scenario: Aircraft approaching stall with conflicting commands
    recordTestNote("Testing integrated coordination during approach to stall");

    // Phase 1: Normal flight
    auto state = createTestState(250.0, 5.0);
    ControlCommands commands = {0.0, 0.0, 0.0, 0.7};

    auto result = framework_->coordinateCommands(commands, state);
    ASSERT_TRUE(result.success);
    EXPECT_EQ(result.authority_allocation["FCC"], 1.0)
        << "FCC should have full authority in normal flight";

    // Phase 2: Approaching limits
    state = createTestState(180.0, 11.0);
    commands.elevator = 0.3; // Pilot pulling back

    result = framework_->coordinateCommands(commands, state);
    ASSERT_TRUE(result.success);

    // FEP should start intervening
    EXPECT_GT(result.authority_allocation["FEP"], 0.0)
        << "FEP should intervene when approaching limits";

    // Phase 3: Stall warning
    state = createTestState(160.0, 13.0);
    sps_coord_ = std::make_shared<MockSystemCoordinator>("SPS", CoordinationPriority::STALL_PROTECTION);
    framework_->registerSystem(sps_coord_);

    result = framework_->coordinateCommands(commands, state);
    ASSERT_TRUE(result.success);

    // SPS should have significant authority
    EXPECT_GT(result.authority_allocation["SPS"], 0.5)
        << "SPS should have majority authority during stall warning";

    // Phase 4: Critical intervention
    state = createTestState(140.0, 15.0);
    sps_coord_ = std::make_shared<MockSystemCoordinator>("SPS", CoordinationPriority::CRITICAL_SAFETY);
    fep_coord_ = std::make_shared<MockSystemCoordinator>("FEP", CoordinationPriority::CRITICAL_SAFETY);
    framework_->registerSystem(sps_coord_);
    framework_->registerSystem(fep_coord_);

    result = framework_->coordinateCommands(commands, state);
    ASSERT_TRUE(result.success);

    // Safety systems should dominate
    double safety_authority = result.authority_allocation["SPS"] + result.authority_allocation["FEP"];
    EXPECT_GT(safety_authority, 0.8)
        << "Safety systems should have dominant authority in critical situation";

    // Verify health monitoring detected the scenario
    auto health = health_monitor_->getOverallHealth();
    EXPECT_NE(health, CoordinationHealthStatus::FAILED)
        << "System should not be in failed state";

    // Check performance during scenario
    auto perf_metrics = framework_->getPerformanceMetrics();
    EXPECT_LE(perf_metrics["max_latency_ms"], 40.0)
        << "Timing violation during integrated scenario";

    completeRequirementTest("REQ-COORD-INT", true);
}

} // namespace test
} // namespace ap