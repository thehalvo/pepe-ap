/**
 * @file real_time_fault_constraint_example.cpp
 * @brief Example demonstrating real-time constraint validation under fault conditions
 * 
 * This example shows how to use the real-time fault constraint validation framework
 * to ensure DO-178C DAL A/B compliance during various fault scenarios.
 * 
 * The example covers:
 * - FCC timing validation (20ms cycle, 40ms total loop) under normal and fault conditions
 * - FEP timing validation (200ms intervention) under sensor failures and processing overload
 * - Sensor pipeline timing validation (50ms end-to-end) under degraded conditions
 * - Stall protection timing validation (1s stick pusher, 5-knot margin) under AoA sensor faults
 * - Fault injection for comprehensive testing
 * - System health monitoring and compliance reporting
 */

#include "real_time_fault_constraint_validation.h"
#include "timing_validation.h"
#include "performance_metrics.h"
#include "logger.h"
#include <iostream>
#include <chrono>
#include <thread>
#include <random>

using namespace ap;

class AutopilotSystemExample {
public:
    AutopilotSystemExample() 
        : faultValidator_(RealTimeFaultConstraintValidation::getInstance())
        , generator_(std::random_device{}())
        , executionTimeDistribution_(15.0, 25.0)
        , interventionTimeDistribution_(150.0, 250.0) {
    }

    void initialize() {
        std::cout << "=== Initializing Real-Time Fault Constraint Validation System ===\n";
        
        // Initialize the fault constraint validation system
        faultValidator_.enableFaultInjectionMode(true);
        RealTimeFaultConstraintValidation::initializeAllFaultRequirements(faultValidator_);
        
        // Setup fault injection scenarios for testing
        setupFaultScenarios();
        
        std::cout << "System initialized successfully.\n\n";
    }

    void runNormalOperationExample() {
        std::cout << "=== Running Normal Operation Example ===\n";
        
        // Simulate normal autopilot operation for 30 cycles
        for (int cycle = 0; cycle < 30; cycle++) {
            // FCC control loop execution
            simulateFCCControlLoop();
            
            // FEP monitoring (every 5 cycles)
            if (cycle % 5 == 0) {
                simulateFEPMonitoring();
            }
            
            // Sensor processing (every cycle)
            simulateSensorProcessing();
            
            // Stall protection monitoring (every 10 cycles)
            if (cycle % 10 == 0) {
                simulateStallProtectionMonitoring();
            }
            
            // Brief pause between cycles
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        
        // Check system health after normal operation
        auto health = faultValidator_.getFaultTimingHealth();
        std::cout << "Normal Operation Results:\n";
        std::cout << "  Overall Compliance Rate: " << (health.overallComplianceRate * 100.0) << "%\n";
        std::cout << "  Total Violations: " << health.totalViolations << "\n";
        std::cout << "  System Healthy: " << (health.systemHealthy ? "YES" : "NO") << "\n\n";
    }

    void runSensorFailureScenario() {
        std::cout << "=== Running Sensor Failure Scenario ===\n";
        
        // Activate sensor failure fault injection
        auto& faultController = faultValidator_.getFaultInjectionController();
        faultController.activateScenario("primary_aoa_failure");
        
        // Set system fault condition
        faultValidator_.setSystemFaultCondition(
            RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
        
        std::cout << "Primary AoA sensor failure injected...\n";
        
        // Simulate operation under sensor failure for 20 cycles
        for (int cycle = 0; cycle < 20; cycle++) {
            // FCC should handle sensor failure gracefully
            simulateFCCControlLoopUnderFault(
                RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
            
            // FEP should adapt to backup sensors
            if (cycle % 3 == 0) {
                simulateFEPMonitoringUnderFault(
                    RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
            }
            
            // Sensor interface should switch to backup
            simulateSensorProcessingUnderFault(
                RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
            
            // Stall protection should maintain functionality
            if (cycle % 7 == 0) {
                simulateStallProtectionUnderFault(
                    RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        
        // Check system performance under fault
        auto health = faultValidator_.getFaultTimingHealth();
        std::cout << "Sensor Failure Scenario Results:\n";
        std::cout << "  Fault Condition Compliance Rate: " << (health.faultConditionComplianceRate * 100.0) << "%\n";
        std::cout << "  Fault Recovery Capable: " << (health.faultRecoveryCapable ? "YES" : "NO") << "\n";
        std::cout << "  Sensor Failure Violations: " << 
                     health.violationsByFaultType[RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE] << "\n";
        
        // Cleanup
        faultController.deactivateScenario("primary_aoa_failure");
        faultValidator_.clearSystemFaultCondition(
            RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE);
        
        std::cout << "Sensor failure scenario completed.\n\n";
    }

    void runMultipleFaultScenario() {
        std::cout << "=== Running Multiple Fault Scenario ===\n";
        
        auto& faultController = faultValidator_.getFaultInjectionController();
        
        // Activate multiple fault scenarios
        faultController.activateScenario("channel_failure");
        faultController.activateScenario("processing_overload");
        
        // Set multiple system fault conditions
        faultValidator_.addSystemFaultCondition(
            RealTimeFaultConstraintValidation::FaultCondition::CHANNEL_FAILURE);
        faultValidator_.addSystemFaultCondition(
            RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD);
        
        std::cout << "Multiple faults injected: Channel failure + Processing overload...\n";
        
        // Simulate operation under multiple faults
        for (int cycle = 0; cycle < 15; cycle++) {
            // System should degrade gracefully but maintain critical functions
            simulateFCCControlLoopUnderFault(
                RealTimeFaultConstraintValidation::FaultCondition::MULTIPLE_FAULTS);
            
            if (cycle % 4 == 0) {
                simulateFEPMonitoringUnderFault(
                    RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD);
            }
            
            simulateSensorProcessingUnderFault(
                RealTimeFaultConstraintValidation::FaultCondition::CHANNEL_FAILURE);
            
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        
        // Assess system performance under multiple faults
        auto health = faultValidator_.getFaultTimingHealth();
        std::cout << "Multiple Fault Scenario Results:\n";
        std::cout << "  Overall Compliance Rate: " << (health.overallComplianceRate * 100.0) << "%\n";
        std::cout << "  Multiple Fault Violations: " << 
                     health.violationsByFaultType[RealTimeFaultConstraintValidation::FaultCondition::MULTIPLE_FAULTS] << "\n";
        std::cout << "  System Healthy: " << (health.systemHealthy ? "YES" : "NO") << "\n";
        
        // Cleanup
        faultController.deactivateAllScenarios();
        faultValidator_.clearAllSystemFaultConditions();
        
        std::cout << "Multiple fault scenario completed.\n\n";
    }

    void generateComplianceReports() {
        std::cout << "=== Generating Compliance Reports ===\n";
        
        // Generate DO-178C compliance reports
        std::string timestamp = std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
        
        std::string complianceReport = "/tmp/fault_compliance_report_" + timestamp + ".txt";
        std::string timingReport = "/tmp/fault_timing_report_" + timestamp + ".txt";
        std::string violationLog = "/tmp/fault_violation_log_" + timestamp + ".txt";
        
        faultValidator_.generateFaultComplianceReport(complianceReport);
        faultValidator_.generateFaultTimingReport(timingReport);
        faultValidator_.exportFaultViolationLog(violationLog);
        
        std::cout << "Reports generated:\n";
        std::cout << "  Compliance Report: " << complianceReport << "\n";
        std::cout << "  Timing Report: " << timingReport << "\n";
        std::cout << "  Violation Log: " << violationLog << "\n\n";
        
        // Display summary
        auto health = faultValidator_.getFaultTimingHealth();
        std::cout << "=== Final System Health Summary ===\n";
        std::cout << "Overall Compliance Rate: " << (health.overallComplianceRate * 100.0) << "%\n";
        std::cout << "Fault Condition Compliance Rate: " << (health.faultConditionComplianceRate * 100.0) << "%\n";
        std::cout << "Total Violations: " << health.totalViolations << "\n";
        std::cout << "Critical Violations: " << health.criticalViolations << "\n";
        std::cout << "System Healthy: " << (health.systemHealthy ? "YES" : "NO") << "\n";
        std::cout << "Fault Recovery Capable: " << (health.faultRecoveryCapable ? "YES" : "NO") << "\n";
        
        std::cout << "\nViolations by Component:\n";
        for (const auto& [component, count] : health.violationsByComponent) {
            std::cout << "  " << component << ": " << count << " violations\n";
        }
        
        std::cout << "\nViolations by Fault Type:\n";
        for (const auto& [faultType, count] : health.violationsByFaultType) {
            std::cout << "  " << faultValidator_.faultConditionToString(faultType) << ": " << count << " violations\n";
        }
    }

private:
    void setupFaultScenarios() {
        auto& faultController = faultValidator_.getFaultInjectionController();
        
        // Primary AoA sensor failure
        RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario aoaFailure;
        aoaFailure.scenarioId = "primary_aoa_failure";
        aoaFailure.description = "Primary AoA sensor failure with backup activation";
        aoaFailure.faultType = RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE;
        aoaFailure.targetComponent = "SensorInterface";
        aoaFailure.duration = std::chrono::milliseconds(10000);
        aoaFailure.startDelay = std::chrono::milliseconds(100);
        aoaFailure.severity = 0.8;
        aoaFailure.active = false;
        faultController.registerScenario(aoaFailure);
        
        // FCC channel failure
        RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario channelFailure;
        channelFailure.scenarioId = "channel_failure";
        channelFailure.description = "FCC channel failure with redundancy management";
        channelFailure.faultType = RealTimeFaultConstraintValidation::FaultCondition::CHANNEL_FAILURE;
        channelFailure.targetComponent = "FlightControlComputer";
        channelFailure.duration = std::chrono::milliseconds(8000);
        channelFailure.startDelay = std::chrono::milliseconds(50);
        channelFailure.severity = 0.9;
        channelFailure.active = false;
        faultController.registerScenario(channelFailure);
        
        // Processing overload
        RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario processingOverload;
        processingOverload.scenarioId = "processing_overload";
        processingOverload.description = "High CPU utilization scenario";
        processingOverload.faultType = RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD;
        processingOverload.targetComponent = "FlightEnvelopeProtection";
        processingOverload.duration = std::chrono::milliseconds(6000);
        processingOverload.startDelay = std::chrono::milliseconds(200);
        processingOverload.severity = 0.7;
        processingOverload.active = false;
        faultController.registerScenario(processingOverload);
    }

    void simulateFCCControlLoop() {
        double executionTime = executionTimeDistribution_(generator_);
        
        // Use timing validator
        VALIDATE_FAULT_TIMING("FlightControlComputer", "controlLoop", 
                             RealTimeFaultConstraintValidation::FaultCondition::NONE);
        
        // Simulate processing
        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(executionTime * 1000)));
        
        // Validate timing
        FCCFaultTimingValidation::validateFaultCycleTime(executionTime, 
            RealTimeFaultConstraintValidation::FaultCondition::NONE);
    }

    void simulateFCCControlLoopUnderFault(RealTimeFaultConstraintValidation::FaultCondition fault) {
        // Under fault conditions, execution time may increase
        double basetime = executionTimeDistribution_(generator_);
        double faultMultiplier = (fault == RealTimeFaultConstraintValidation::FaultCondition::MULTIPLE_FAULTS) ? 1.4 : 1.2;
        double executionTime = basetime * faultMultiplier;
        
        VALIDATE_FAULT_TIMING("FlightControlComputer", "controlLoop", fault);
        
        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(executionTime * 1000)));
        
        FCCFaultTimingValidation::validateFaultCycleTime(executionTime, fault);
    }

    void simulateFEPMonitoring() {
        double interventionTime = interventionTimeDistribution_(generator_);
        
        VALIDATE_FAULT_TIMING("FlightEnvelopeProtection", "processEnvelopeViolation",
                             RealTimeFaultConstraintValidation::FaultCondition::NONE);
        
        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(interventionTime * 1000)));
        
        // Create timing record
        FEPFaultTimingValidation::FEPFaultInterventionTiming timing;
        timing.envelopeParameter = "AoA";
        timing.normalInterventionTimeMs = interventionTime;
        timing.faultInterventionTimeMs = interventionTime;
        timing.activeFault = RealTimeFaultConstraintValidation::FaultCondition::NONE;
        timing.interventionCompliant = interventionTime <= 200.0;
        timing.degradedModeCompliant = true;
        timing.faultDetectionTimeMs = 30.0;
        timing.envelopeRecoveryTimeMs = 500.0;
        
        FEPFaultTimingValidation::validateFaultIntervention(timing);
    }

    void simulateFEPMonitoringUnderFault(RealTimeFaultConstraintValidation::FaultCondition fault) {
        double baseTime = interventionTimeDistribution_(generator_);
        double faultMultiplier = (fault == RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD) ? 1.3 : 1.1;
        double interventionTime = baseTime * faultMultiplier;
        
        VALIDATE_FAULT_TIMING("FlightEnvelopeProtection", "processEnvelopeViolation", fault);
        
        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(interventionTime * 1000)));
        
        FEPFaultTimingValidation::FEPFaultInterventionTiming timing;
        timing.envelopeParameter = "AoA";
        timing.normalInterventionTimeMs = baseTime;
        timing.faultInterventionTimeMs = interventionTime;
        timing.activeFault = fault;
        timing.interventionCompliant = interventionTime <= (fault == RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD ? 300.0 : 240.0);
        timing.degradedModeCompliant = interventionTime <= 350.0;
        timing.faultDetectionTimeMs = 80.0;
        timing.envelopeRecoveryTimeMs = 1200.0;
        
        FEPFaultTimingValidation::validateFaultIntervention(timing);
    }

    void simulateSensorProcessing() {
        double processingTime = 20.0 + (generator_() % 10); // 20-30ms
        
        VALIDATE_FAULT_TIMING("SensorInterface", "processSensorData",
                             RealTimeFaultConstraintValidation::FaultCondition::NONE);
        
        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(processingTime * 1000)));
        
        SensorFaultTimingValidation::SensorFaultTiming timing;
        timing.sensorType = "AoA";
        timing.normalProcessingTimeMs = processingTime;
        timing.faultProcessingTimeMs = processingTime;
        timing.normalLatencyMs = processingTime * 2.0;
        timing.faultLatencyMs = processingTime * 2.0;
        timing.faultDetectionTimeMs = 150.0;
        timing.sensorFault = RealTimeFaultConstraintValidation::FaultCondition::NONE;
        timing.processingCompliant = processingTime <= 25.0;
        timing.latencyCompliant = timing.normalLatencyMs <= 50.0;
        timing.faultDetectionCompliant = true;
        timing.redundancySwitchSuccessful = true;
        timing.redundancySwitchTimeMs = 80.0;
        
        SensorFaultTimingValidation::validateSensorFaultTiming(timing);
    }

    void simulateSensorProcessingUnderFault(RealTimeFaultConstraintValidation::FaultCondition fault) {
        double baseTime = 20.0 + (generator_() % 10);
        double faultMultiplier = 1.3;
        double processingTime = baseTime * faultMultiplier;
        
        VALIDATE_FAULT_TIMING("SensorInterface", "processSensorData", fault);
        
        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(processingTime * 1000)));
        
        SensorFaultTimingValidation::SensorFaultTiming timing;
        timing.sensorType = "AoA";
        timing.normalProcessingTimeMs = baseTime;
        timing.faultProcessingTimeMs = processingTime;
        timing.normalLatencyMs = baseTime * 2.0;
        timing.faultLatencyMs = processingTime * 2.0;
        timing.faultDetectionTimeMs = 180.0;
        timing.sensorFault = fault;
        timing.processingCompliant = processingTime <= 30.0;
        timing.latencyCompliant = timing.faultLatencyMs <= 60.0;
        timing.faultDetectionCompliant = timing.faultDetectionTimeMs <= 200.0;
        timing.redundancySwitchSuccessful = true;
        timing.redundancySwitchTimeMs = 120.0;
        
        SensorFaultTimingValidation::validateSensorFaultTiming(timing);
    }

    void simulateStallProtectionMonitoring() {
        // Simulate stall warning timing (normally 5-knot margin = ~3 seconds)
        double warningTime = 4500.0; // 4.5 seconds
        double pusherTime = 800.0;   // 0.8 seconds
        
        VALIDATE_FAULT_TIMING("StallProtection", "processStallWarning",
                             RealTimeFaultConstraintValidation::FaultCondition::NONE);
        
        StallProtectionFaultTimingValidation::StallProtectionFaultTiming timing;
        timing.normalWarningTimeMs = warningTime;
        timing.faultWarningTimeMs = warningTime;
        timing.normalPusherTimeMs = pusherTime;
        timing.faultPusherTimeMs = pusherTime;
        timing.activeFault = RealTimeFaultConstraintValidation::FaultCondition::NONE;
        timing.warningCompliant = warningTime <= 5000.0;
        timing.pusherCompliant = pusherTime <= 1000.0;
        timing.degradedModeCompliant = true;
        timing.aoaFaultDetectionTimeMs = 400.0;
        timing.stallRecoveryTimeMs = 2500.0;
        
        StallProtectionFaultTimingValidation::validateStallProtectionFaultTiming(timing);
    }

    void simulateStallProtectionUnderFault(RealTimeFaultConstraintValidation::FaultCondition fault) {
        // Under fault, margins may be reduced slightly
        double warningTime = 5200.0; // Reduced to 5.2 seconds (reduced margin)
        double pusherTime = 1100.0;  // Slightly longer activation time
        
        VALIDATE_FAULT_TIMING("StallProtection", "processStallWarning", fault);
        
        StallProtectionFaultTimingValidation::StallProtectionFaultTiming timing;
        timing.normalWarningTimeMs = 4500.0;
        timing.faultWarningTimeMs = warningTime;
        timing.normalPusherTimeMs = 800.0;
        timing.faultPusherTimeMs = pusherTime;
        timing.activeFault = fault;
        timing.warningCompliant = warningTime <= 6000.0; // Degraded limit
        timing.pusherCompliant = pusherTime <= 1200.0;   // Degraded limit
        timing.degradedModeCompliant = timing.warningCompliant && timing.pusherCompliant;
        timing.aoaFaultDetectionTimeMs = 450.0;
        timing.stallRecoveryTimeMs = 3200.0;
        
        StallProtectionFaultTimingValidation::validateStallProtectionFaultTiming(timing);
    }

    RealTimeFaultConstraintValidation& faultValidator_;
    std::mt19937 generator_;
    std::uniform_real_distribution<double> executionTimeDistribution_;
    std::uniform_real_distribution<double> interventionTimeDistribution_;
};

int main() {
    try {
        std::cout << "Real-Time Fault Constraint Validation Example\n";
        std::cout << "==============================================\n\n";
        
        AutopilotSystemExample example;
        
        // Initialize the system
        example.initialize();
        
        // Run normal operation example
        example.runNormalOperationExample();
        
        // Run sensor failure scenario
        example.runSensorFailureScenario();
        
        // Run multiple fault scenario
        example.runMultipleFaultScenario();
        
        // Generate compliance reports
        example.generateComplianceReports();
        
        std::cout << "\n=== Example Completed Successfully ===\n";
        std::cout << "This example demonstrated:\n";
        std::cout << "1. Normal operation timing validation\n";
        std::cout << "2. Fault injection and timing validation under faults\n";
        std::cout << "3. Multiple fault scenario handling\n";
        std::cout << "4. System health monitoring and assessment\n";
        std::cout << "5. DO-178C compliance reporting\n\n";
        
        std::cout << "The system validates all timing requirements per the detailed\n";
        std::cout << "certification criteria for autopilot systems:\n";
        std::cout << "- FCC: 20ms cycle time, 40ms total loop delay\n";
        std::cout << "- FEP: 200ms intervention time\n";
        std::cout << "- Sensors: 40Hz processing, 50ms end-to-end latency\n";
        std::cout << "- Stall Protection: 5-knot margin, 1s stick pusher\n";
        std::cout << "- All with appropriate degradation under fault conditions\n";
        
        return 0;
        
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}