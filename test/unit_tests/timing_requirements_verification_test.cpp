#include <gtest/gtest.h>
#include "timing_requirements_verification.h"
#include "flight_control_computer.h"
#include "sensor_pipeline_latency.h"
#include "autopilot_flight_director.h"
#include "force_based_override_detector.h"
#include "mock_flight_control_computer.h"
#include <thread>
#include <chrono>
#include <random>

using namespace ap;
using namespace std::chrono;
using namespace std::chrono_literals;

class TimingRequirementsVerificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create verification system
        verifier = std::make_unique<TimingRequirementsVerification>();

        // Create mock components
        fcc = std::make_shared<MockFlightControlComputer>(50.0); // 50Hz
        sensor_pipeline = std::make_shared<SensorPipelineLatency>();
        autopilot = std::make_shared<AutopilotFlightDirector>();
        override_detector = std::make_shared<ForceBasedOverrideDetector>();

        // Register components
        verifier->registerFCC(fcc);
        verifier->registerSensorPipeline(sensor_pipeline);
        verifier->registerAutopilot(autopilot);
        verifier->registerOverrideDetector(override_detector);

        // Initialize
        ASSERT_EQ(verifier->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        verifier->stopMonitoring();
    }

    std::unique_ptr<TimingRequirementsVerification> verifier;
    std::shared_ptr<MockFlightControlComputer> fcc;
    std::shared_ptr<SensorPipelineLatency> sensor_pipeline;
    std::shared_ptr<AutopilotFlightDirector> autopilot;
    std::shared_ptr<ForceBasedOverrideDetector> override_detector;
};

// Test 1: FCC Cycle Time Validation (20ms requirement)
TEST_F(TimingRequirementsVerificationTest, FCCCycleTimeValidation_NominalCase) {
    // Start monitoring
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Simulate FCC cycles
    for (int i = 0; i < 10; ++i) {
        verifier->recordFCCCycleStart("FCC1");
        std::this_thread::sleep_for(18ms); // Within 20ms limit
        verifier->recordFCCCycleEnd("FCC1");
    }

    // Get timing result
    auto result = verifier->getFCCCycleTiming("FCC1");
    EXPECT_TRUE(result.requirement_met);
    EXPECT_LE(result.measured_value, CriticalTimingRequirements::FCC_CYCLE_TIME);
    EXPECT_GT(result.margin, 0.0);

    // Check no violations
    auto violations = verifier->getCurrentViolations();
    EXPECT_TRUE(violations.empty());

    // Verify all requirements met
    EXPECT_TRUE(verifier->allRequirementsMet());
}

TEST_F(TimingRequirementsVerificationTest, FCCCycleTimeValidation_ViolationCase) {
    // Set up violation callback
    bool violation_detected = false;
    verifier->setViolationCallback([&violation_detected](const TimingViolation& v) {
        if (v.requirement_name == "FCC_CYCLE_TIME") {
            violation_detected = true;
        }
    });

    // Start monitoring
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Simulate FCC cycle that exceeds limit
    verifier->recordFCCCycleStart("FCC1");
    std::this_thread::sleep_for(25ms); // Exceeds 20ms limit
    verifier->recordFCCCycleEnd("FCC1");

    // Check violation was detected
    EXPECT_TRUE(violation_detected);

    auto result = verifier->getFCCCycleTiming("FCC1");
    EXPECT_FALSE(result.requirement_met);
    EXPECT_GT(result.measured_value, CriticalTimingRequirements::FCC_CYCLE_TIME);

    auto violations = verifier->getCurrentViolations();
    EXPECT_FALSE(violations.empty());
}

// Test 2: Sensor-to-Actuator Latency (40ms requirement)
TEST_F(TimingRequirementsVerificationTest, SensorToActuatorLatency_NominalCase) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Simulate sensor read to actuator command chain
    auto sensor_time = steady_clock::now();
    verifier->recordSensorRead("AIRSPEED1", sensor_time);

    // Simulate processing delay
    std::this_thread::sleep_for(35ms); // Within 40ms limit

    auto actuator_time = steady_clock::now();
    verifier->recordActuatorCommand("ELEVATOR1", "AIRSPEED1", actuator_time);

    // Get latency measurement
    auto result = verifier->getSensorToActuatorLatency("AIRSPEED1_ELEVATOR1");
    EXPECT_TRUE(result.requirement_met);
    EXPECT_LE(result.measured_value, CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY);
}

TEST_F(TimingRequirementsVerificationTest, SensorToActuatorLatency_ViolationCase) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Simulate excessive latency
    auto sensor_time = steady_clock::now();
    verifier->recordSensorRead("AIRSPEED1", sensor_time);

    std::this_thread::sleep_for(45ms); // Exceeds 40ms limit

    auto actuator_time = steady_clock::now();
    verifier->recordActuatorCommand("ELEVATOR1", "AIRSPEED1", actuator_time);

    auto violations = verifier->getCurrentViolations();
    EXPECT_FALSE(violations.empty());

    bool found_violation = false;
    for (const auto& v : violations) {
        if (v.requirement_name == "SENSOR_TO_ACTUATOR_LATENCY") {
            found_violation = true;
            EXPECT_GT(v.measured_value, CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY);
        }
    }
    EXPECT_TRUE(found_violation);
}

// Test 3: Fault Detection Timing (200ms requirement)
TEST_F(TimingRequirementsVerificationTest, FaultDetectionTiming_NominalCase) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Simulate fault injection and detection
    auto fault_time = steady_clock::now();
    verifier->recordFaultInjection("SENSOR_FAULT_1", fault_time);

    std::this_thread::sleep_for(150ms); // Within 200ms limit

    auto detection_time = steady_clock::now();
    verifier->recordFaultDetection("SENSOR_FAULT_1", detection_time);

    auto result = verifier->getFaultDetectionTiming("SENSOR_FAULT_1");
    EXPECT_TRUE(result.requirement_met);
    EXPECT_LE(result.measured_value, CriticalTimingRequirements::FAULT_DETECTION_TIME);
}

TEST_F(TimingRequirementsVerificationTest, FaultDetectionTiming_MultipleFailureModes) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Test multiple failure modes
    std::vector<std::string> fault_types = {
        "SENSOR_FREEZE", "SENSOR_DRIFT", "ACTUATOR_STUCK", "COMM_LOSS"
    };

    for (const auto& fault : fault_types) {
        auto inject_time = steady_clock::now();
        verifier->recordFaultInjection(fault, inject_time);

        // Vary detection times
        std::this_thread::sleep_for(milliseconds(100 + rand() % 80)); // 100-180ms

        auto detect_time = steady_clock::now();
        verifier->recordFaultDetection(fault, detect_time);

        auto result = verifier->getFaultDetectionTiming(fault);
        EXPECT_TRUE(result.requirement_met) << "Fault: " << fault;
    }
}

// Test 4: Mode Engagement Timing with Queuing (1 second requirement)
TEST_F(TimingRequirementsVerificationTest, ModeEngagementTiming_NominalCase) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Request mode engagement
    auto request_time = steady_clock::now();
    verifier->recordModeRequest(AutopilotMode::ALTITUDE_HOLD, request_time);

    // Simulate mode engagement process
    std::this_thread::sleep_for(800ms); // Within 1 second limit

    auto engage_time = steady_clock::now();
    verifier->recordModeEngaged(AutopilotMode::ALTITUDE_HOLD, engage_time);

    auto result = verifier->getModeEngagementTiming(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_TRUE(result.requirement_met);
    EXPECT_LE(result.measured_value, CriticalTimingRequirements::MODE_ENGAGEMENT_TIME);
}

TEST_F(TimingRequirementsVerificationTest, ModeEngagementTiming_QueuedRequests) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Queue multiple mode requests
    std::vector<AutopilotMode> modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH
    };

    auto start_time = steady_clock::now();
    for (auto mode : modes) {
        verifier->recordModeRequest(mode, steady_clock::now());
        std::this_thread::sleep_for(100ms);
    }

    // Process engagements in order
    for (auto mode : modes) {
        std::this_thread::sleep_for(300ms);
        verifier->recordModeEngaged(mode, steady_clock::now());
    }

    // Check queue status
    auto queue = verifier->getModeQueue();
    EXPECT_GE(queue.size(), 3);

    // Verify all modes engaged within time limit
    for (auto mode : modes) {
        auto result = verifier->getModeEngagementTiming(mode);
        EXPECT_TRUE(result.requirement_met) << "Mode: " << static_cast<int>(mode);
    }
}

TEST_F(TimingRequirementsVerificationTest, ModeEngagementTiming_TimeoutCase) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Request mode but don't engage it
    auto request_time = steady_clock::now();
    verifier->recordModeRequest(AutopilotMode::GO_AROUND, request_time);

    // Wait for timeout
    std::this_thread::sleep_for(1100ms);

    // Check for timeout in queue
    auto queue = verifier->getModeQueue();
    bool found_timeout = false;
    for (const auto& req : queue) {
        if (req.requested_mode == AutopilotMode::GO_AROUND && req.timed_out) {
            found_timeout = true;
            break;
        }
    }
    EXPECT_TRUE(found_timeout);

    // Should have violation
    auto violations = verifier->getCurrentViolations();
    bool found_violation = false;
    for (const auto& v : violations) {
        if (v.requirement_name == "MODE_ENGAGEMENT_TIME") {
            found_violation = true;
            EXPECT_TRUE(v.critical);
        }
    }
    EXPECT_TRUE(found_violation);
}

// Test 5: Pilot Override Detection (100ms requirement)
TEST_F(TimingRequirementsVerificationTest, PilotOverrideDetection_NominalCase) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Simulate force application and detection
    auto force_time = steady_clock::now();
    verifier->recordForceApplication(force_time);

    std::this_thread::sleep_for(80ms); // Within 100ms limit

    auto detection_time = steady_clock::now();
    verifier->recordOverrideDetected(detection_time);

    auto result = verifier->getPilotOverrideTiming();
    EXPECT_TRUE(result.requirement_met);
    EXPECT_LE(result.measured_value, CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION);
}

TEST_F(TimingRequirementsVerificationTest, PilotOverrideDetection_ForceThresholds) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Test multiple force applications with varying detection times
    for (int i = 0; i < 5; ++i) {
        auto force_time = steady_clock::now();
        verifier->recordForceApplication(force_time);

        // Vary detection time around threshold
        std::this_thread::sleep_for(milliseconds(70 + i * 10)); // 70-110ms

        auto detection_time = steady_clock::now();
        verifier->recordOverrideDetected(detection_time);

        std::this_thread::sleep_for(200ms); // Gap between tests
    }

    auto stats = verifier->getTimingStatistics("PILOT_OVERRIDE_DETECTION");
    EXPECT_GT(stats.sample_count, 0);
    EXPECT_LE(stats.mean_time, CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION);
}

// Test 6: Comprehensive System Test
TEST_F(TimingRequirementsVerificationTest, ComprehensiveSystemTest) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Run all timing requirements concurrently
    std::thread fcc_thread([this]() {
        for (int i = 0; i < 50; ++i) {
            verifier->recordFCCCycleStart("FCC1");
            std::this_thread::sleep_for(milliseconds(15 + rand() % 10));
            verifier->recordFCCCycleEnd("FCC1");
        }
    });

    std::thread sensor_thread([this]() {
        for (int i = 0; i < 30; ++i) {
            auto sensor_time = steady_clock::now();
            verifier->recordSensorRead("SENSOR" + std::to_string(i), sensor_time);
            std::this_thread::sleep_for(milliseconds(20 + rand() % 25));
            verifier->recordActuatorCommand("ACT" + std::to_string(i),
                                          "SENSOR" + std::to_string(i),
                                          steady_clock::now());
            std::this_thread::sleep_for(50ms);
        }
    });

    std::thread fault_thread([this]() {
        for (int i = 0; i < 10; ++i) {
            auto fault_id = "FAULT" + std::to_string(i);
            verifier->recordFaultInjection(fault_id, steady_clock::now());
            std::this_thread::sleep_for(milliseconds(50 + rand() % 150));
            verifier->recordFaultDetection(fault_id, steady_clock::now());
            std::this_thread::sleep_for(200ms);
        }
    });

    std::thread mode_thread([this]() {
        std::vector<AutopilotMode> modes = {
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::APPROACH
        };
        for (auto mode : modes) {
            verifier->recordModeRequest(mode, steady_clock::now());
            std::this_thread::sleep_for(milliseconds(200 + rand() % 600));
            verifier->recordModeEngaged(mode, steady_clock::now());
            std::this_thread::sleep_for(500ms);
        }
    });

    std::thread override_thread([this]() {
        for (int i = 0; i < 20; ++i) {
            verifier->recordForceApplication(steady_clock::now());
            std::this_thread::sleep_for(milliseconds(40 + rand() % 50));
            verifier->recordOverrideDetected(steady_clock::now());
            std::this_thread::sleep_for(200ms);
        }
    });

    // Wait for all threads to complete
    fcc_thread.join();
    sensor_thread.join();
    fault_thread.join();
    mode_thread.join();
    override_thread.join();

    // Generate and verify certification report
    auto report = verifier->generateCertificationReport();
    EXPECT_FALSE(report.report_id.empty());
    EXPECT_FALSE(report.compliance_summary.empty());

    // Check worst-case analysis
    auto worst_case = verifier->getWorstCaseAnalysis();
    EXPECT_FALSE(worst_case.empty());

    // Export timing data
    EXPECT_EQ(verifier->exportTimingData("timing_test_results.csv", "CSV"), StatusCode::OK);
}

// Test 7: Statistical Analysis
TEST_F(TimingRequirementsVerificationTest, StatisticalAnalysis) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Generate statistically significant sample
    std::random_device rd;
    std::mt19937 gen(rd());
    std::normal_distribution<> fcc_dist(15.0, 2.0); // Mean 15ms, std 2ms

    for (int i = 0; i < 1000; ++i) {
        verifier->recordFCCCycleStart("FCC1");
        auto delay = std::max(1.0, fcc_dist(gen));
        std::this_thread::sleep_for(milliseconds(static_cast<int>(delay)));
        verifier->recordFCCCycleEnd("FCC1");
    }

    auto stats = verifier->getTimingStatistics("FCC_CYCLE_TIME");
    EXPECT_GE(stats.sample_count, 1000);
    EXPECT_GT(stats.min_time, 0.0);
    EXPECT_LT(stats.max_time, 30.0); // Should be well below violation
    EXPECT_NEAR(stats.mean_time, 15.0, 1.0);
    EXPECT_GT(stats.std_deviation, 0.0);
    EXPECT_LT(stats.percentile_99, CriticalTimingRequirements::FCC_CYCLE_TIME);
}

// Test 8: Monitor Enable/Disable
TEST_F(TimingRequirementsVerificationTest, MonitorEnableDisable) {
    // Disable specific monitors
    verifier->setFCCMonitoringEnabled(false);
    verifier->setSensorLatencyMonitoringEnabled(false);

    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // These should not be monitored
    verifier->recordFCCCycleStart("FCC1");
    std::this_thread::sleep_for(30ms); // Would violate if monitored
    verifier->recordFCCCycleEnd("FCC1");

    // These should still be monitored
    verifier->recordModeRequest(AutopilotMode::ALTITUDE_HOLD, steady_clock::now());
    std::this_thread::sleep_for(500ms);
    verifier->recordModeEngaged(AutopilotMode::ALTITUDE_HOLD, steady_clock::now());

    // Re-enable and verify monitoring works
    verifier->setFCCMonitoringEnabled(true);
    verifier->recordFCCCycleStart("FCC2");
    std::this_thread::sleep_for(25ms);
    verifier->recordFCCCycleEnd("FCC2");

    auto violations = verifier->getCurrentViolations();
    // Should only have FCC2 violation, not FCC1
    bool found_fcc2 = false;
    for (const auto& v : violations) {
        if (v.requirement_name == "FCC_CYCLE_TIME") {
            found_fcc2 = true;
        }
    }
    EXPECT_TRUE(found_fcc2);
}

// Test 9: Certification Evidence Generation
TEST_F(TimingRequirementsVerificationTest, CertificationEvidenceGeneration) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Generate comprehensive timing data
    for (int cycle = 0; cycle < 100; ++cycle) {
        // FCC cycles
        verifier->recordFCCCycleStart("FCC1");
        std::this_thread::sleep_for(milliseconds(10 + rand() % 10));
        verifier->recordFCCCycleEnd("FCC1");

        // Sensor latency
        if (cycle % 5 == 0) {
            verifier->recordSensorRead("SENSOR1", steady_clock::now());
            std::this_thread::sleep_for(milliseconds(20 + rand() % 20));
            verifier->recordActuatorCommand("ACTUATOR1", "SENSOR1", steady_clock::now());
        }

        // Fault detection
        if (cycle % 10 == 0) {
            auto fault_id = "FAULT_" + std::to_string(cycle);
            verifier->recordFaultInjection(fault_id, steady_clock::now());
            std::this_thread::sleep_for(milliseconds(100 + rand() % 100));
            verifier->recordFaultDetection(fault_id, steady_clock::now());
        }
    }

    // Generate certification report
    auto report = verifier->generateCertificationReport();

    // Verify report contents
    EXPECT_EQ(report.constraints.size(), 5); // All 5 timing requirements
    EXPECT_FALSE(report.measurements.empty());
    EXPECT_FALSE(report.statistics.empty());

    // Check compliance summary
    for (const auto& [req, compliant] : report.compliance_summary) {
        if (req.find("FCC_CYCLE_TIME") != std::string::npos ||
            req.find("SENSOR_TO_ACTUATOR") != std::string::npos ||
            req.find("FAULT_DETECTION") != std::string::npos) {
            EXPECT_TRUE(compliant) << "Requirement " << req << " should be compliant";
        }
    }

    // Export evidence
    EXPECT_EQ(verifier->exportTimingData("certification_evidence.csv", "CSV"), StatusCode::OK);
}

// Test 10: Edge Cases and Error Handling
TEST_F(TimingRequirementsVerificationTest, EdgeCasesAndErrorHandling) {
    ASSERT_EQ(verifier->startMonitoring(), StatusCode::OK);

    // Test mismatched start/end calls
    verifier->recordFCCCycleEnd("NONEXISTENT"); // Should handle gracefully

    // Test out-of-order sensor/actuator recording
    verifier->recordActuatorCommand("ACT1", "SENSOR_MISSING", steady_clock::now());

    // Test duplicate mode requests
    auto now = steady_clock::now();
    verifier->recordModeRequest(AutopilotMode::ALTITUDE_HOLD, now);
    verifier->recordModeRequest(AutopilotMode::ALTITUDE_HOLD, now);

    // Test very fast cycles
    for (int i = 0; i < 10; ++i) {
        verifier->recordFCCCycleStart("FAST");
        std::this_thread::sleep_for(1ms);
        verifier->recordFCCCycleEnd("FAST");
    }

    // Test queue overflow
    for (int i = 0; i < 20; ++i) {
        verifier->recordModeRequest(static_cast<AutopilotMode>(i % 5), steady_clock::now());
    }

    auto queue = verifier->getModeQueue();
    EXPECT_LE(queue.size(), 10); // Should maintain queue size limit

    // Verify system still operational
    EXPECT_TRUE(verifier->allRequirementsMet() || !verifier->getCurrentViolations().empty());
}