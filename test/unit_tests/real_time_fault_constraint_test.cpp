#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <chrono>
#include <thread>
#include "real_time_fault_constraint_validation.h"
#include "timing_validation.h"
#include "performance_metrics.h"

namespace ap {
namespace test {

class RealTimeFaultConstraintTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize the fault constraint validation system
        validator_ = &RealTimeFaultConstraintValidation::getInstance();
        validator_->enableFaultInjectionMode(true);
        
        // Initialize all fault requirements
        RealTimeFaultConstraintValidation::initializeAllFaultRequirements(*validator_);
        
        // Clear any existing fault conditions
        validator_->clearAllSystemFaultConditions();
        
        // Setup test scenarios
        setupTestScenarios();
    }

    void TearDown() override {
        // Cleanup after tests
        validator_->clearAllSystemFaultConditions();
        validator_->getFaultInjectionController().deactivateAllScenarios();
        validator_->enableFaultInjectionMode(false);
    }

    void setupTestScenarios() {
        auto& faultController = validator_->getFaultInjectionController();
        
        // Sensor failure scenario
        RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario sensorFailure;
        sensorFailure.scenarioId = "sensor_failure_test";
        sensorFailure.description = "Primary AoA sensor failure test";
        sensorFailure.faultType = RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE;
        sensorFailure.targetComponent = "SensorInterface";
        sensorFailure.duration = std::chrono::milliseconds(5000);
        sensorFailure.startDelay = std::chrono::milliseconds(100);
        sensorFailure.severity = 0.8;
        sensorFailure.active = false;
        faultController.registerScenario(sensorFailure);
        
        // Channel failure scenario
        RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario channelFailure;
        channelFailure.scenarioId = "channel_failure_test";
        channelFailure.description = "FCC channel failure test";
        channelFailure.faultType = RealTimeFaultConstraintValidation::FaultCondition::CHANNEL_FAILURE;
        channelFailure.targetComponent = "FlightControlComputer";
        channelFailure.duration = std::chrono::milliseconds(3000);
        channelFailure.startDelay = std::chrono::milliseconds(50);
        channelFailure.severity = 0.9;
        channelFailure.active = false;
        faultController.registerScenario(channelFailure);
        
        // Processing overload scenario
        RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario processingOverload;
        processingOverload.scenarioId = "processing_overload_test";
        processingOverload.description = "High CPU utilization test";
        processingOverload.faultType = RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD;
        processingOverload.targetComponent = "FlightEnvelopeProtection";
        processingOverload.duration = std::chrono::milliseconds(2000);
        processingOverload.startDelay = std::chrono::milliseconds(200);
        processingOverload.severity = 0.7;
        processingOverload.active = false;
        faultController.registerScenario(processingOverload);
        
        // Multiple faults scenario
        RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario multipleFaults;
        multipleFaults.scenarioId = "multiple_faults_test";
        multipleFaults.description = "Multiple simultaneous faults test";
        multipleFaults.faultType = RealTimeFaultConstraintValidation::FaultCondition::MULTIPLE_FAULTS;
        multipleFaults.targetComponent = "System";
        multipleFaults.duration = std::chrono::milliseconds(4000);
        multipleFaults.startDelay = std::chrono::milliseconds(300);
        multipleFaults.severity = 1.0;
        multipleFaults.active = false;
        faultController.registerScenario(multipleFaults);
    }

    // Helper function to simulate FCC control loop execution
    void simulateFCCControlLoop(double executionTimeMs, 
                               RealTimeFaultConstraintValidation::FaultCondition fault = 
                               RealTimeFaultConstraintValidation::FaultCondition::NONE,
                               bool simulateProcessing = true) {
        VALIDATE_FAULT_TIMING("FlightControlComputer", "controlLoop", fault);
        
        // Simulate processing time
        if (simulateProcessing) {
            std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(executionTimeMs * 1000)));
        }
        
        // Validate against FCC requirements
        FCCFaultTimingValidation::validateFaultCycleTime(executionTimeMs, fault);
    }
    
    // Helper function to simulate FEP intervention
    void simulateFEPIntervention(double interventionTimeMs,
                                const std::string& parameter,
                                RealTimeFaultConstraintValidation::FaultCondition fault = 
                                RealTimeFaultConstraintValidation::FaultCondition::NONE,
                                bool simulateProcessing = true) {
        VALIDATE_FAULT_TIMING("FlightEnvelopeProtection", "processEnvelopeViolation", fault);
        
        // Simulate processing time
        if (simulateProcessing) {
            std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(interventionTimeMs * 1000)));
        }
        
        // Create timing record
        FEPFaultTimingValidation::FEPFaultInterventionTiming timing;
        timing.envelopeParameter = parameter;
        timing.normalInterventionTimeMs = 200.0;
        timing.faultInterventionTimeMs = interventionTimeMs;
        timing.activeFault = fault;
        timing.interventionCompliant = interventionTimeMs <= (fault == RealTimeFaultConstraintValidation::FaultCondition::NONE ? 200.0 : 240.0);
        timing.degradedModeCompliant = interventionTimeMs <= 300.0;
        timing.faultDetectionTimeMs = 50.0;
        timing.envelopeRecoveryTimeMs = 1000.0;
        
        FEPFaultTimingValidation::validateFaultIntervention(timing);
    }
    
    // Helper function to simulate sensor processing
    void simulateSensorProcessing(const std::string& sensorType,
                                 double processingTimeMs,
                                 RealTimeFaultConstraintValidation::FaultCondition fault = 
                                 RealTimeFaultConstraintValidation::FaultCondition::NONE,
                                 bool simulateProcessing = true) {
        VALIDATE_FAULT_TIMING("SensorInterface", "processSensorData", fault);
        
        // Simulate processing time
        if (simulateProcessing) {
            std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(processingTimeMs * 1000)));
        }
        
        // Create timing record
        SensorFaultTimingValidation::SensorFaultTiming timing;
        timing.sensorType = sensorType;
        timing.normalProcessingTimeMs = 25.0;
        timing.faultProcessingTimeMs = processingTimeMs;
        timing.normalLatencyMs = 50.0;
        timing.faultLatencyMs = processingTimeMs * 2.0; // Assume latency is 2x processing time
        timing.faultDetectionTimeMs = 200.0;
        timing.sensorFault = fault;
        timing.processingCompliant = processingTimeMs <= (fault == RealTimeFaultConstraintValidation::FaultCondition::NONE ? 25.0 : 30.0);
        timing.latencyCompliant = timing.faultLatencyMs <= (fault == RealTimeFaultConstraintValidation::FaultCondition::NONE ? 50.0 : 60.0);
        timing.faultDetectionCompliant = timing.faultDetectionTimeMs <= 200.0;
        timing.redundancySwitchSuccessful = true;
        timing.redundancySwitchTimeMs = 100.0;
        
        SensorFaultTimingValidation::validateSensorFaultTiming(timing);
    }
    
    // Helper function to simulate stall protection
    void simulateStallProtection(double warningTimeMs, double pusherTimeMs,
                                RealTimeFaultConstraintValidation::FaultCondition fault = 
                                RealTimeFaultConstraintValidation::FaultCondition::NONE,
                                bool simulateProcessing = true) {
        VALIDATE_FAULT_TIMING("StallProtection", "processStallWarning", fault);
        
        // Simulate processing time for warning
        if (simulateProcessing) {
            std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(warningTimeMs * 1000)));
        }
        
        // Create timing record
        StallProtectionFaultTimingValidation::StallProtectionFaultTiming timing;
        timing.normalWarningTimeMs = 5000.0; // 5-knot margin = ~3s
        timing.faultWarningTimeMs = warningTimeMs;
        timing.normalPusherTimeMs = 1000.0;
        timing.faultPusherTimeMs = pusherTimeMs;
        timing.activeFault = fault;
        timing.warningCompliant = warningTimeMs <= (fault == RealTimeFaultConstraintValidation::FaultCondition::NONE ? 5000.0 : 6000.0);
        timing.pusherCompliant = pusherTimeMs <= (fault == RealTimeFaultConstraintValidation::FaultCondition::NONE ? 1000.0 : 1200.0);
        timing.degradedModeCompliant = timing.warningCompliant && timing.pusherCompliant;
        timing.aoaFaultDetectionTimeMs = 500.0;
        timing.stallRecoveryTimeMs = 3000.0;
        
        StallProtectionFaultTimingValidation::validateStallProtectionFaultTiming(timing);
    }

    RealTimeFaultConstraintValidation* validator_;
};

// =============================================================================
// Test Cases: Normal Operation Timing Validation
// =============================================================================

TEST_F(RealTimeFaultConstraintTest, FCC_NormalOperationCompliance) {
    // Test FCC control loop under normal conditions
    for (int i = 0; i < 10; i++) {
        simulateFCCControlLoop(5.0); // Within 20ms limit
    }
    
    // Verify compliance
    EXPECT_TRUE(FCCFaultTimingValidation::isFaultTimingCompliant());
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.overallComplianceRate, 0.95);
    EXPECT_EQ(health.criticalViolations, 0);
}

    TEST_F(RealTimeFaultConstraintTest, FEP_NormalOperationCompliance) {
    // Test FEP intervention under normal conditions
    for (int i = 0; i < 5; i++) {
        simulateFEPIntervention(80.0, "AoA"); // Within 200ms limit
        simulateFEPIntervention(90.0, "Speed"); // Within 200ms limit
    }
    
    // Verify compliance
    EXPECT_TRUE(FEPFaultTimingValidation::isFaultInterventionCompliant());
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.overallComplianceRate, 0.95);
}

TEST_F(RealTimeFaultConstraintTest, Sensor_NormalOperationCompliance) {
    // Test sensor processing under normal conditions
    for (int i = 0; i < 8; i++) {
        simulateSensorProcessing("AoA", 5.0); // Within 25ms limit
        simulateSensorProcessing("Airspeed", 6.0); // Within 25ms limit
    }
    
    // Verify compliance
    EXPECT_TRUE(SensorFaultTimingValidation::isSensorFaultTimingCompliant());
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.overallComplianceRate, 0.95);
}

TEST_F(RealTimeFaultConstraintTest, StallProtection_NormalOperationCompliance) {
    // Test stall protection under normal conditions
    for (int i = 0; i < 3; i++) {
        simulateStallProtection(100.0, 900.0); // Within limits
    }
    
    // Verify compliance
    EXPECT_TRUE(StallProtectionFaultTimingValidation::isStallProtectionFaultCompliant());
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.overallComplianceRate, 0.95);
}

// =============================================================================
// Test Cases: Fault Condition Timing Validation
// =============================================================================

TEST_F(RealTimeFaultConstraintTest, FCC_SensorFailureCompliance) {
    // Set sensor failure condition
    validator_->setSystemFaultCondition(RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
    
    // Test FCC control loop under sensor failure
    for (int i = 0; i < 10; i++) {
        simulateFCCControlLoop(10.0, RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE); // Within 24ms fault limit
    }
    
    // Verify compliance under fault condition
    EXPECT_TRUE(FCCFaultTimingValidation::isFaultTimingCompliant());
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.faultConditionComplianceRate, 0.95);
}

TEST_F(RealTimeFaultConstraintTest, FCC_ChannelFailureCompliance) {
    // Set channel failure condition
    validator_->setSystemFaultCondition(RealTimeFaultConstraintValidation::FaultCondition::CHANNEL_FAILURE);
    
    // Test FCC control loop under channel failure
    for (int i = 0; i < 10; i++) {
        simulateFCCControlLoop(10.0, RealTimeFaultConstraintValidation::FaultCondition::CHANNEL_FAILURE); // Within 26ms fault limit
    }
    
    // Verify compliance under fault condition
    EXPECT_TRUE(FCCFaultTimingValidation::isFaultTimingCompliant());
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.faultConditionComplianceRate, 0.95);
}

TEST_F(RealTimeFaultConstraintTest, FEP_ProcessingOverloadCompliance) {
    // Set processing overload condition
    validator_->setSystemFaultCondition(RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD);
    
    // Test FEP intervention under processing overload
    for (int i = 0; i < 5; i++) {
        simulateFEPIntervention(180.0, "AoA", RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD); // Within 300ms fault limit
    }
    
    // Verify compliance under fault condition
    EXPECT_TRUE(FEPFaultTimingValidation::isFaultInterventionCompliant());
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.faultConditionComplianceRate, 0.95);
}

TEST_F(RealTimeFaultConstraintTest, Sensor_FaultConditionCompliance) {
    // Set sensor failure condition
    validator_->setSystemFaultCondition(RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
    
    // Test sensor processing under fault condition
    for (int i = 0; i < 8; i++) {
        simulateSensorProcessing("AoA", 10.0, RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE); // Within 30ms fault limit
    }
    
    // Verify compliance under fault condition
    EXPECT_TRUE(SensorFaultTimingValidation::isSensorFaultTimingCompliant());
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.faultConditionComplianceRate, 0.95);
}

TEST_F(RealTimeFaultConstraintTest, StallProtection_FaultConditionCompliance) {
    // Set sensor degraded condition
    validator_->setSystemFaultCondition(RealTimeFaultConstraintValidation::FaultCondition::SENSOR_DEGRADED);
    
    // Test stall protection under degraded condition
    for (int i = 0; i < 3; i++) {
        simulateStallProtection(100.0, 1100.0, RealTimeFaultConstraintValidation::FaultCondition::SENSOR_DEGRADED); // Within degraded limits
    }
    
    // Verify compliance under fault condition
    EXPECT_TRUE(StallProtectionFaultTimingValidation::isStallProtectionFaultCompliant());
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.faultConditionComplianceRate, 0.95);
}

// =============================================================================
// Test Cases: Timing Violations
// =============================================================================

TEST_F(RealTimeFaultConstraintTest, FCC_TimingViolationDetection) {
    size_t initialViolations = validator_->getFaultTimingHealth().totalViolations;
    
    // Cause timing violations
    simulateFCCControlLoop(25.0); // Exceeds 20ms normal limit
    simulateFCCControlLoop(30.0, RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE); // Exceeds 24ms fault limit
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.totalViolations, initialViolations);
    EXPECT_LT(health.overallComplianceRate, 1.0);
}

TEST_F(RealTimeFaultConstraintTest, FEP_TimingViolationDetection) {
    size_t initialViolations = validator_->getFaultTimingHealth().totalViolations;
    
    // Cause timing violations
    simulateFEPIntervention(250.0, "AoA"); // Exceeds 200ms normal limit
    simulateFEPIntervention(350.0, "Speed", RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD); // Exceeds 300ms fault limit
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.totalViolations, initialViolations);
    EXPECT_LT(health.overallComplianceRate, 1.0);
}

// =============================================================================
// Test Cases: Fault Injection Framework
// =============================================================================

TEST_F(RealTimeFaultConstraintTest, FaultInjectionActivation) {
    auto& faultController = validator_->getFaultInjectionController();
    
    // Activate sensor failure scenario
    faultController.activateScenario("sensor_failure_test");
    
    // Verify fault is active
    EXPECT_TRUE(faultController.isFaultActive(RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE));
    EXPECT_GT(faultController.getFaultSeverity(RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE), 0.0);
    
    // Wait for scenario duration (shortened for test)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Deactivate scenario
    faultController.deactivateScenario("sensor_failure_test");
}

TEST_F(RealTimeFaultConstraintTest, MultipleFaultInjection) {
    auto& faultController = validator_->getFaultInjectionController();
    
    // Activate multiple scenarios
    faultController.activateScenario("sensor_failure_test");
    faultController.activateScenario("channel_failure_test");
    
    // Verify multiple faults are active
    EXPECT_TRUE(faultController.isFaultActive(RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE));
    EXPECT_TRUE(faultController.isFaultActive(RealTimeFaultConstraintValidation::FaultCondition::CHANNEL_FAILURE));
    
    // Test system behavior under multiple faults
    validator_->addSystemFaultCondition(RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
    validator_->addSystemFaultCondition(RealTimeFaultConstraintValidation::FaultCondition::CHANNEL_FAILURE);
    
    auto currentFaults = validator_->getCurrentFaultConditions();
    EXPECT_EQ(currentFaults.size(), 2);
    
    // Cleanup
    faultController.deactivateAllScenarios();
    validator_->clearAllSystemFaultConditions();
}

// =============================================================================
// Test Cases: System Health Assessment
// =============================================================================

TEST_F(RealTimeFaultConstraintTest, SystemHealthAssessment) {
    // Run mixed operations with some violations
    simulateFCCControlLoop(18.0); // Normal - compliant
    simulateFCCControlLoop(25.0); // Normal - violation
    simulateFCCControlLoop(22.0, RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE); // Fault - compliant
    simulateFCCControlLoop(30.0, RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE); // Fault - violation
    
    simulateFEPIntervention(180.0, "AoA"); // Normal - compliant
    simulateFEPIntervention(250.0, "Speed"); // Normal - violation
    
    auto health = validator_->getFaultTimingHealth();
    
    // Verify health metrics are reasonable
    EXPECT_LT(health.overallComplianceRate, 1.0); // Some violations occurred
    EXPECT_GT(health.overallComplianceRate, 0.0); // Some operations were compliant
    EXPECT_GT(health.totalViolations, 0);
    EXPECT_FALSE(health.systemHealthy); // Should be false due to violations
    
    // Check violation breakdown
    EXPECT_GT(health.violationsByComponent["FlightControlComputer"], 0);
    EXPECT_GT(health.violationsByComponent["FlightEnvelopeProtection"], 0);
}

TEST_F(RealTimeFaultConstraintTest, FaultRecoveryCapabilityAssessment) {
    // Test fault recovery capability with good performance under faults
    validator_->setSystemFaultCondition(RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
    
    // Run compliant operations under fault conditions
    for (int i = 0; i < 20; i++) {
        simulateFCCControlLoop(10.0, RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
        simulateFEPIntervention(100.0, "AoA", RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
        simulateSensorProcessing("AoA", 10.0, RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
    }
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_TRUE(health.faultRecoveryCapable);
    EXPECT_GT(health.faultConditionComplianceRate, 0.95);
}

// =============================================================================
// Test Cases: Compliance Reporting
// =============================================================================

TEST_F(RealTimeFaultConstraintTest, ComplianceReportGeneration) {
    // Generate some test data
    simulateFCCControlLoop(18.0);
    simulateFCCControlLoop(25.0); // Violation
    simulateFEPIntervention(180.0, "AoA");
    simulateSensorProcessing("AoA", 22.0);
    
    // Generate reports
    std::string reportPath = "/tmp/fault_compliance_report_test.txt";
    std::string timingPath = "/tmp/fault_timing_report_test.txt";
    std::string violationPath = "/tmp/fault_violation_log_test.txt";
    
    EXPECT_NO_THROW(validator_->generateFaultComplianceReport(reportPath));
    EXPECT_NO_THROW(validator_->generateFaultTimingReport(timingPath));
    EXPECT_NO_THROW(validator_->exportFaultViolationLog(violationPath));
    
    // Verify files were created (basic check)
    std::ifstream reportFile(reportPath);
    EXPECT_TRUE(reportFile.good());
    reportFile.close();
}

// =============================================================================
// Performance and Stress Tests
// =============================================================================

TEST_F(RealTimeFaultConstraintTest, HighVolumeTimingValidation) {
    auto startTime = std::chrono::high_resolution_clock::now();
    
    // Process high volume of timing validations
    for (int i = 0; i < 1000; i++) {
        simulateFCCControlLoop(15.0 + (i % 5),
                               RealTimeFaultConstraintValidation::FaultCondition::NONE,
                               false); // Varying execution times
        if (i % 100 == 0) {
            simulateFEPIntervention(150.0 + (i % 50), "AoA",
                                    RealTimeFaultConstraintValidation::FaultCondition::NONE,
                                    false);
        }
        if (i % 50 == 0) {
            simulateSensorProcessing("AoA", 20.0 + (i % 5),
                                     RealTimeFaultConstraintValidation::FaultCondition::NONE,
                                     false);
        }
    }
    
    auto endTime = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);
    
    // Verify performance
    EXPECT_LT(duration.count(), 10000); // Should complete within 10 seconds
    
    auto health = validator_->getFaultTimingHealth();
    EXPECT_GT(health.overallComplianceRate, 0.8); // Most should be compliant
}

} // namespace test
} // namespace ap
