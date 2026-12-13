#include <gtest/gtest.h>
#include <chrono>
#include "timing_validation.h"
#include "timing_validation_system.cpp"

using namespace ap;

namespace {

ap::TimingValidation::TimingMeasurement makeTimingMeasurement(
    const std::string& component,
    const std::string& function,
    double execution_time_ms) {
    const auto end_time = std::chrono::high_resolution_clock::now();
    const auto elapsed = std::chrono::duration_cast<
        std::chrono::high_resolution_clock::duration>(
            std::chrono::duration<double, std::milli>(execution_time_ms));

    ap::TimingValidation::TimingMeasurement measurement{};
    measurement.startTime = end_time - elapsed;
    measurement.endTime = end_time;
    measurement.executionTimeMs = execution_time_ms;
    measurement.componentName = component;
    measurement.functionName = function;
    measurement.iterationCount = 1;
    return measurement;
}

}  // namespace

/**
 * @brief Timing validation test suite for DO-178C compliance
 * 
 * This test suite validates that all timing requirements are properly enforced
 * and that the timing validation framework functions correctly.
 */
class TimingValidationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize the comprehensive timing validation system
        TimingValidationSystem::initializeComprehensiveTimingValidation();
        
        // Get reference to the timing validator
        validator_ = &TimingValidation::getInstance();
    }
    
    void TearDown() override {
        // Reset validation state for next test
        validator_ = nullptr;
    }
    
    TimingValidation* validator_;
};

TEST_F(TimingValidationTest, StreamingSensorTimingPreservesStatisticsAndViolationEvidence) {
    RecordProperty("requirements", "PR-FCC-02 PR-SIF-04 CR-PT-01 CR-PT-02");
    const std::string component = "SensorPublication";
    const std::string function = "IndependentSensorChannels";
    validator_->registerRequirement({"PublicationTiming", component, function, 2.0, 1.6,
                                     DesignAssuranceLevel::DAL_A, "Sensor processing", true, true});

    std::size_t callbacks = 0;
    validator_->setViolationCallback([&](const TimingValidation::TimingViolation& violation) {
        ++callbacks;
        const auto stats = validator_->getComponentStats(component);
        EXPECT_EQ(stats.totalMeasurements, 4097u);
        EXPECT_EQ(stats.violationCount, 1u);
        EXPECT_EQ(stats.violations.size(), 1u);
        EXPECT_EQ(validator_->getViolations(component).size(), 1u);
        EXPECT_EQ(violation.requirementId, "PublicationTiming");
        EXPECT_TRUE(violation.warning_only);
        EXPECT_DOUBLE_EQ(violation.excessTimeMs, 0.5);
    });
    for (int i = 0; i < 4096; ++i) {
        validator_->recordTiming(makeTimingMeasurement(component, function, i % 2 == 0 ? 1.0 : 2.0));
    }
    EXPECT_EQ(callbacks, 0u);
    EXPECT_TRUE(validator_->validateTiming(component, function, 2.0));
    EXPECT_FALSE(validator_->validateTiming(component, function, 2.5));
    validator_->recordTiming(makeTimingMeasurement(component, function, 2.5));
    validator_->enableRequirement("PublicationTiming", false);
    EXPECT_TRUE(validator_->validateTiming(component, function, 2.5));
    validator_->recordTiming(makeTimingMeasurement(component, function, 2.5));
    validator_->setViolationCallback({});

    const auto stats = validator_->getComponentStats(component);
    EXPECT_EQ(callbacks, 1u);
    EXPECT_EQ(stats.totalMeasurements, 4098u);
    EXPECT_EQ(stats.violationCount, 1u);
    EXPECT_DOUBLE_EQ(stats.violationRate, 1.0 / 4098.0);
    EXPECT_DOUBLE_EQ(stats.minTimeMs, 1.0);
    EXPECT_DOUBLE_EQ(stats.maxTimeMs, 2.5);
    EXPECT_DOUBLE_EQ(stats.worstCaseTimeMs, 2.5);
    EXPECT_NEAR(stats.avgTimeMs, (4096.0 * 1.5 + 5.0) / 4098.0, 1e-12);
    ASSERT_EQ(stats.violations.size(), 1u);
    EXPECT_EQ(stats.violations.front().functionName, function);
}

/**
 * @brief Test FCC timing validation per Section 1.2 & 1.3
 */
TEST_F(TimingValidationTest, FCCTimingValidation) {
    // Test FCC cycle time requirement (≤ 20ms)
    {
        EXPECT_TRUE(validator_->validateTiming("FlightControlComputer", "controlLoop", 5.0));
    }
    
    // Test FCC cycle time violation (> 20ms)
    {
        EXPECT_FALSE(validator_->validateTiming("FlightControlComputer", "controlLoop", 25.0));
    }
    
    // Test FCC total loop delay requirement (≤ 40ms)
    {
        EXPECT_TRUE(validator_->validateTiming(
            "FlightControlComputer", "sensorToActuatorLoop", 25.0));
    }
    
    // Verify specific timing validation functions
    FCCTimingValidation::validateCycleTime(15.0); // Should pass
    FCCTimingValidation::validateCycleTime(25.0); // Should log violation
    
    FCCTimingValidation::validateLoopDelay(35.0); // Should pass
    FCCTimingValidation::validateLoopDelay(45.0); // Should log violation
    
    EXPECT_EQ(FCCTimingValidation::getViolationCount(), 2); // Two violations logged
}

TEST_F(TimingValidationTest, FCCBreakdownPublishesFixedSizeMonitoringEvents) {
    FCCSafetyEvent queued_event;
    while (FCCTimingValidation::tryReadMonitoringEvent(queued_event)) {
    }

    FCCTimingValidation::enableContinuousMonitoring(true);
    FCCTimingValidation::resetViolationCount();

    FCCTimingValidation::FCCTimingBreakdown breakdown{};
    breakdown.sensorReadTime = 1.0;
    breakdown.dataValidationTime = 2.0;
    breakdown.controlLawComputationTime = 3.0;
    breakdown.actuatorCommandTime = 4.0;
    breakdown.healthMonitoringTime = 5.0;
    breakdown.crossChannelCheckTime = 0.5;
    breakdown.totalCycleTime = 21.0;
    breakdown.totalLoopDelay = 41.0;
    breakdown.sensorInputTime = std::chrono::steady_clock::now();
    breakdown.loopDelayMeasured = true;
    breakdown.cycleTimeCompliant = false;
    breakdown.loopDelayCompliant = false;

    FCCTimingValidation::recordTimingBreakdown(breakdown);

    const auto published = FCCTimingValidation::getLatestBreakdown();
    EXPECT_TRUE(published.loopDelayMeasured);
    EXPECT_EQ(published.sensorInputTime, breakdown.sensorInputTime);
    EXPECT_DOUBLE_EQ(published.sensorReadTime, breakdown.sensorReadTime);
    EXPECT_DOUBLE_EQ(published.controlLawComputationTime,
                     breakdown.controlLawComputationTime);
    EXPECT_DOUBLE_EQ(published.totalCycleTime, breakdown.totalCycleTime);
    EXPECT_DOUBLE_EQ(published.totalLoopDelay, breakdown.totalLoopDelay);
    EXPECT_FALSE(FCCTimingValidation::isCycleTimeCompliant());
    EXPECT_FALSE(FCCTimingValidation::isLoopDelayCompliant());
    EXPECT_EQ(FCCTimingValidation::getViolationCount(), 2U);

    ASSERT_TRUE(FCCTimingValidation::tryReadMonitoringEvent(queued_event));
    EXPECT_EQ(queued_event.code, FCCSafetyEventCode::CYCLE_TIME_VIOLATION);
    EXPECT_DOUBLE_EQ(queued_event.value, 21.0);
    ASSERT_TRUE(FCCTimingValidation::tryReadMonitoringEvent(queued_event));
    EXPECT_EQ(queued_event.code, FCCSafetyEventCode::LOOP_DELAY_VIOLATION);
    EXPECT_DOUBLE_EQ(queued_event.value, 41.0);
    EXPECT_FALSE(FCCTimingValidation::tryReadMonitoringEvent(queued_event));

    // An iteration without a new input cannot validate or repeat the last delay.
    breakdown.totalCycleTime = 10.0;
    breakdown.cycleTimeCompliant = true;
    breakdown.loopDelayMeasured = false;
    breakdown.loopDelayCompliant = true;
    FCCTimingValidation::recordTimingBreakdown(breakdown);
    const auto idle = FCCTimingValidation::getLatestBreakdown();
    EXPECT_TRUE(idle.cycleTimeCompliant);
    EXPECT_FALSE(idle.loopDelayMeasured);
    EXPECT_DOUBLE_EQ(idle.totalLoopDelay, 0.0);
    EXPECT_EQ(idle.sensorInputTime, TimePoint{});
    EXPECT_FALSE(FCCTimingValidation::isLoopDelayCompliant());
    EXPECT_EQ(FCCTimingValidation::getViolationCount(), 2U);
    EXPECT_FALSE(FCCTimingValidation::tryReadMonitoringEvent(queued_event));

    FCCTimingValidation::enableContinuousMonitoring(false);
}

/**
 * @brief Test Flight Director timing validation per Section 2.1 & 2.2
 */
TEST_F(TimingValidationTest, AFDTimingValidation) {
    // Test mode engagement timing requirement (≤ 1000ms)
    {
        EXPECT_TRUE(validator_->validateTiming(
            "AutopilotFlightDirector", "engageMode", 800.0));
    }
    
    // Test pilot override timing requirement (≤ 100ms)
    {
        EXPECT_TRUE(validator_->validateTiming(
            "AutopilotFlightDirector", "processInputs", 50.0));
    }
    
    // Test annunciation timing requirement (≤ 500ms)
    {
        EXPECT_TRUE(validator_->validateTiming(
            "ModeAnnunciationManager", "processAnnunciationTiming", 300.0));
    }
    
    // Test specific AFD timing validation functions
    AFDTimingValidation::ModeTransitionTiming modeTransition;
    modeTransition.fromMode = AutopilotMode::NONE;
    modeTransition.toMode = AutopilotMode::ALTITUDE_HOLD;
    modeTransition.transitionTimeMs = 800.0; // Within limit
    modeTransition.annunciationTimeMs = 300.0; // Within limit
    modeTransition.transitionCompliant = true;
    modeTransition.annunciationCompliant = true;
    modeTransition.timestamp = std::chrono::system_clock::now();
    
    AFDTimingValidation::validateModeTransition(modeTransition);
    
    AFDTimingValidation::PilotOverrideTiming pilotOverride;
    pilotOverride.detectionTimeMs = 30.0;
    pilotOverride.responseTimeMs = 60.0; // Within 100ms limit
    pilotOverride.withinRequirement = true;
    pilotOverride.timestamp = std::chrono::system_clock::now();
    
    AFDTimingValidation::validatePilotOverride(pilotOverride);
    
    EXPECT_TRUE(AFDTimingValidation::isTransitionTimingCompliant());
    EXPECT_TRUE(AFDTimingValidation::isOverrideTimingCompliant());
}

/**
 * @brief Test Sensor Interface timing validation per Section 3.1 & 3.2
 */
TEST_F(TimingValidationTest, BasicSensorTimingValidation) {
    // Test sensor processing timing requirement (40Hz = ≤ 25ms)
    {
        EXPECT_TRUE(validator_->validateTiming("SensorInterface", "update", 10.0));
    }
    
    // Test sensor pipeline latency requirement (≤ 50ms)
    {
        EXPECT_TRUE(validator_->validateTiming("SensorInterface", "sensorPipeline", 20.0));
    }
    
    // Test sensor fault detection timing requirement (≤ 200ms)
    {
        EXPECT_TRUE(validator_->validateTiming("SensorInterface", "faultDetection", 150.0));
    }
    
    // Test specific sensor timing validation functions
    BasicSensorTimingValidation::validateProcessingTime("AirDataSensor", 15.0); // Should pass
    BasicSensorTimingValidation::validateLatency("InertialSensor", 35.0); // Should pass
    BasicSensorTimingValidation::validateFaultDetection("PitotStatic", 120.0); // Should pass
    
    // Test violations
    BasicSensorTimingValidation::validateProcessingTime("SlowSensor", 30.0); // Should violate 25ms limit
    BasicSensorTimingValidation::validateLatency("SlowPipeline", 60.0); // Should violate 50ms limit
    BasicSensorTimingValidation::validateFaultDetection("SlowFaultDetector", 250.0); // Should violate 200ms limit
    
    EXPECT_FALSE(BasicSensorTimingValidation::isProcessingCompliant("SlowSensor"));
    EXPECT_FALSE(BasicSensorTimingValidation::isLatencyCompliant("SlowPipeline"));
    EXPECT_FALSE(BasicSensorTimingValidation::isFaultDetectionCompliant("SlowFaultDetector"));
}

/**
 * @brief Test FEP timing validation per Section 4.1 & 4.2
 */
TEST_F(TimingValidationTest, FEPTimingValidation) {
    // Test FEP intervention timing requirement (≤ 200ms)
    {
        EXPECT_TRUE(validator_->validateTiming(
            "FlightEnvelopeProtection", "protectCommands", 150.0));
    }
    
    // Test FEP monitoring timing requirement (≤ 50ms)
    {
        EXPECT_TRUE(validator_->validateTiming("FlightEnvelopeProtection", "update", 30.0));
    }
    
    // Test specific FEP timing validation functions
    FEPTimingValidation::FEPInterventionTiming intervention;
    intervention.envelopeParameter = "AoA";
    intervention.detectionTimeMs = 50.0;
    intervention.interventionTimeMs = 100.0;
    intervention.totalResponseTimeMs = 150.0; // Within 200ms limit
    intervention.interventionCompliant = true;
    intervention.timestamp = std::chrono::system_clock::now();
    
    FEPTimingValidation::validateIntervention(intervention);
    
    EXPECT_TRUE(FEPTimingValidation::isInterventionTimingCompliant());
    EXPECT_LE(FEPTimingValidation::getAverageInterventionTime(), 200.0);
}

/**
 * @brief Test Stall Protection timing validation per Section 5.1 & 5.2
 */
TEST_F(TimingValidationTest, StallProtectionTimingValidation) {
    // Test stall warning timing requirement (fast response)
    {
        EXPECT_TRUE(validator_->validateTiming(
            "StallProtectionSystem", "updateStickShaker", 50.0));
    }
    
    // Test stick pusher activation timing requirement (≤ 1000ms)
    {
        EXPECT_TRUE(validator_->validateTiming(
            "StallProtectionSystem", "updateStickPusher", 800.0));
    }
    
    // Test stall detection timing requirement (≤ 50ms)
    {
        EXPECT_TRUE(validator_->validateTiming("StallProtectionSystem", "update", 30.0));
    }
    
    // Test specific stall protection timing validation functions
    StallProtectionTimingValidation::validateWarningTime(60.0); // Should pass
    StallProtectionTimingValidation::validatePusherActivation(800.0); // Should pass
    
    // Test violations
    StallProtectionTimingValidation::validateWarningTime(150.0); // Should violate 100ms limit
    StallProtectionTimingValidation::validatePusherActivation(1200.0); // Should violate 1000ms limit
    
    EXPECT_FALSE(StallProtectionTimingValidation::isWarningTimingCompliant());
    EXPECT_FALSE(StallProtectionTimingValidation::isPusherTimingCompliant());
}

/**
 * @brief Test timing validation framework functionality
 */
TEST_F(TimingValidationTest, TimingValidationFramework) {
    // Test requirement registration
    TimingValidation::TimingRequirement testReq;
    testReq.requirementId = "TEST-TIME-001";
    testReq.componentName = "TestComponent";
    testReq.functionName = "testFunction";
    testReq.maxTimeMs = 100.0;
    testReq.warningThresholdMs = 80.0;
    testReq.dal = DesignAssuranceLevel::DAL_A;
    testReq.description = "Test timing requirement";
    testReq.enabled = true;
    
    validator_->registerRequirement(testReq);
    
    // Test timing measurement
    TimingValidation::TimingMeasurement measurement;
    measurement.startTime = std::chrono::high_resolution_clock::now() - std::chrono::milliseconds(50);
    measurement.endTime = std::chrono::high_resolution_clock::now();
    measurement.executionTimeMs = 50.0;
    measurement.componentName = "TestComponent";
    measurement.functionName = "testFunction";
    measurement.iterationCount = 1;
    
    validator_->recordTiming(measurement);
    
    // Test compliance validation
    EXPECT_TRUE(validator_->validateTiming("TestComponent", "testFunction", 80.0)); // Within limit
    EXPECT_FALSE(validator_->validateTiming("TestComponent", "testFunction", 120.0)); // Exceeds limit
    
    // Test statistics
    auto componentStats = validator_->getComponentStats("TestComponent");
    EXPECT_EQ(componentStats.componentName, "TestComponent");
    EXPECT_GT(componentStats.totalMeasurements, 0);
    
    // Test system health
    auto systemHealth = validator_->getSystemHealth();
    EXPECT_GT(systemHealth.overallComplianceRate, 0.0);
    EXPECT_LE(systemHealth.overallComplianceRate, 1.0);
}

/**
 * @brief Test timing violation detection and reporting
 */
TEST_F(TimingValidationTest, TimingViolationDetection) {
    bool violationDetected = false;
    
    // Set up violation callback
    validator_->setViolationCallback([&violationDetected](const TimingValidation::TimingViolation& violation) {
        violationDetected = true;
        EXPECT_EQ(violation.componentName, "TestComponent");
        EXPECT_EQ(violation.functionName, "slowFunction");
        EXPECT_GT(violation.excessTimeMs, 0.0);
    });
    
    // Register a tight timing requirement
    TimingValidation::TimingRequirement tightReq;
    tightReq.requirementId = "TEST-TIGHT-001";
    tightReq.componentName = "TestComponent";
    tightReq.functionName = "slowFunction";
    tightReq.maxTimeMs = 10.0; // Very tight requirement
    tightReq.warningThresholdMs = 8.0;
    tightReq.dal = DesignAssuranceLevel::DAL_A;
    tightReq.description = "Tight timing requirement for testing";
    tightReq.enabled = true;
    
    validator_->registerRequirement(tightReq);
    
    validator_->recordTiming(makeTimingMeasurement("TestComponent", "slowFunction", 15.0));
    
    // Verify violation was detected
    EXPECT_TRUE(violationDetected);
    
    // Check violation records
    auto violations = validator_->getViolations("TestComponent");
    EXPECT_GT(violations.size(), 0);
    
    auto systemHealth = validator_->getSystemHealth();
    EXPECT_GT(systemHealth.totalViolations, 0);
}

/**
 * @brief Test comprehensive system timing compliance
 */
TEST_F(TimingValidationTest, SystemTimingCompliance) {
    // Simulate system operation with various components
    const auto recordCompliantMeasurement = [this](const std::string& component,
                                                    const std::string& function,
                                                    double execution_time_ms) {
        const auto start_time = std::chrono::high_resolution_clock::now();
        TimingValidation::TimingMeasurement measurement{};
        measurement.startTime = start_time;
        measurement.endTime = start_time + std::chrono::duration_cast<
            std::chrono::high_resolution_clock::duration>(
                std::chrono::duration<double, std::milli>(execution_time_ms));
        measurement.executionTimeMs = execution_time_ms;
        measurement.componentName = component;
        measurement.functionName = function;
        measurement.iterationCount = 1;
        validator_->recordTiming(measurement);
    };
    
    // Simulate compliant FCC operation
    for (int i = 0; i < 10; ++i) {
        recordCompliantMeasurement("FlightControlComputer", "controlLoop", 10.0);
    }
    
    // Simulate compliant AFD operation
    for (int i = 0; i < 5; ++i) {
        recordCompliantMeasurement("AutopilotFlightDirector", "processInputs", 30.0);
    }
    
    // Simulate compliant sensor operation
    for (int i = 0; i < 20; ++i) {
        recordCompliantMeasurement("SensorInterface", "update", 15.0);
    }
    
    // Check overall system compliance
    auto systemHealth = validator_->getSystemHealth();
    EXPECT_TRUE(systemHealth.systemHealthy);
    EXPECT_GT(systemHealth.overallComplianceRate, 0.95); // Should be > 95%
    EXPECT_EQ(systemHealth.criticalViolations, 0); // No critical violations
    
    // Verify system compliance check
    EXPECT_TRUE(TimingValidationSystem::verifySystemTimingCompliance());
}

/**
 * @brief Performance test for timing validation overhead
 */
TEST_F(TimingValidationTest, TimingValidationOverhead) {
    const int iterations = 1000;
    
    // Measure overhead of timing validation
    auto start = std::chrono::high_resolution_clock::now();
    
    for (int i = 0; i < iterations; ++i) {
        auto timingValidator = validator_->createValidator("PerformanceTest", "testFunction");
    }
    
    auto end = std::chrono::high_resolution_clock::now();
    auto totalTime = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    auto avgOverhead = totalTime / iterations;
    
    // Timing validation overhead should be minimal (< 100 microseconds per measurement)
    EXPECT_LT(avgOverhead, 100);
    
    std::cout << "Timing validation overhead: " << avgOverhead << " microseconds per measurement" << std::endl;
}

/**
 * @brief Test report generation functionality
 */
TEST_F(TimingValidationTest, ReportGeneration) {
    // Generate timing data with fixed measurements.
    for (int i = 0; i < 5; ++i) {
        validator_->recordTiming(makeTimingMeasurement("ReportTest", "function1", 10.0));
    }
    
    // Generate reports
    std::string reportFile = "/tmp/timing_validation_test_report.txt";
    validator_->generateComplianceReport(reportFile);
    
    // Check that report file exists and has content
    std::ifstream report(reportFile);
    EXPECT_TRUE(report.is_open());
    
    std::string line;
    std::getline(report, line);
    EXPECT_FALSE(line.empty()); // Report should have content
    
    report.close();
    
    // Test system-wide report generation
    TimingValidationSystem::generateTimingValidationReport("/tmp/system_timing_report.txt");
}
