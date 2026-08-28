#include "timing_validation.h"
#include "logger.h"
#include <memory>

namespace ap {

/**
 * @brief Comprehensive timing validation system initialization for DO-178C compliance
 * 
 * This function initializes all timing validation requirements for the autopilot system
 * components per the detailed requirements specification.
 */
class TimingValidationSystem {
public:
    /**
     * @brief Initialize all timing validation requirements for DO-178C compliance
     */
    static void initializeComprehensiveTimingValidation() {
        auto& validator = TimingValidation::getInstance();

        validator.reset();
        FCCTimingValidation::resetViolationCount();
        
        Logger::info("Initializing comprehensive timing validation system per DO-178C requirements...");
        
        // Initialize FCC timing requirements (Section 1.2 & 1.3)
        initializeFCCTimingRequirements(validator);
        
        // Initialize Flight Director timing requirements (Section 2.1 & 2.2)
        initializeAFDTimingRequirements(validator);
        
        // Initialize Sensor Interface timing requirements (Section 3.1 & 3.2)
        initializeSensorTimingRequirements(validator);
        
        // Initialize FEP timing requirements (Section 4.1 & 4.2)
        initializeFEPTimingRequirements(validator);
        
        // Initialize Stall Protection timing requirements (Section 5.1 & 5.2)
        initializeStallProtectionTimingRequirements(validator);
        
        // Enable real-time monitoring with 100ms period
        validator.enableRealTimeMonitoring(true);
        validator.setMonitoringPeriod(std::chrono::milliseconds(100));
        
        // Set up violation callback for critical timing violations
        validator.setViolationCallback([](const TimingValidation::TimingViolation& violation) {
            if (violation.critical && !violation.warning_only) {
                Logger::error("CRITICAL TIMING VIOLATION: " + violation.requirementId + 
                         " - " + violation.componentName + "::" + violation.functionName +
                         " exceeded " + std::to_string(violation.requiredTimeMs) + "ms by " +
                         std::to_string(violation.excessTimeMs) + "ms");
            } else {
                Logger::warning("Timing violation: " + violation.requirementId + 
                           " - " + violation.componentName + "::" + violation.functionName +
                           " exceeded " + std::to_string(violation.requiredTimeMs) + "ms by " +
                           std::to_string(violation.excessTimeMs) + "ms");
            }
        });
        
        // Initialize component-specific timing validators
        FCCTimingValidation::initialize();
        AFDTimingValidation::initialize();
        BasicSensorTimingValidation::initialize();
        FEPTimingValidation::initialize();
        StallProtectionTimingValidation::initialize();
        
        // Enable continuous monitoring for critical components
        FCCTimingValidation::enableContinuousMonitoring(true);
        
        Logger::info("Comprehensive timing validation system initialized successfully");
        Logger::info("Real-time timing monitoring enabled for all components");
    }
    
    /**
     * @brief Initialize FCC timing requirements per Section 1.2 & 1.3
     */
    static void initializeFCCTimingRequirements(TimingValidation& validator) {
        // FCC-TIME-001: FCC cycle time shall not exceed 20ms
        TimingValidation::TimingRequirement fccCycleReq;
        fccCycleReq.requirementId = "FCC-TIME-001";
        fccCycleReq.componentName = "FlightControlComputer";
        fccCycleReq.functionName = "controlLoop";
        fccCycleReq.maxTimeMs = 20.0;
        fccCycleReq.warningThresholdMs = 16.0; // 80% of limit
        fccCycleReq.dal = DesignAssuranceLevel::DAL_A;
        fccCycleReq.description = "FCC iteration cycle shall complete within 20ms (Section 1.2)";
        fccCycleReq.enabled = true;
        fccCycleReq.warning_only = true;
        validator.registerRequirement(fccCycleReq);
        
        // FCC-TIME-002: Total loop delay shall not exceed 40ms
        TimingValidation::TimingRequirement fccLoopReq;
        fccLoopReq.requirementId = "FCC-TIME-002";
        fccLoopReq.componentName = "FlightControlComputer";
        fccLoopReq.functionName = "sensorToActuatorLoop";
        fccLoopReq.maxTimeMs = 40.0;
        fccLoopReq.warningThresholdMs = 32.0; // 80% of limit
        fccLoopReq.dal = DesignAssuranceLevel::DAL_A;
        fccLoopReq.description = "Total loop delay from sensor input to actuator command shall not exceed 40ms (Section 1.2)";
        fccLoopReq.enabled = true;
        fccLoopReq.warning_only = true;
        validator.registerRequirement(fccLoopReq);
        
        // FCC-TIME-003: Fault detection timing
        TimingValidation::TimingRequirement fccFaultReq;
        fccFaultReq.requirementId = "FCC-TIME-003";
        fccFaultReq.componentName = "FlightControlComputer";
        fccFaultReq.functionName = "faultDetection";
        fccFaultReq.maxTimeMs = 100.0;
        fccFaultReq.warningThresholdMs = 80.0; // 80% of limit
        fccFaultReq.dal = DesignAssuranceLevel::DAL_A;
        fccFaultReq.description = "FCC fault detection shall complete within 100ms (Section 1.3)";
        fccFaultReq.enabled = true;
        validator.registerRequirement(fccFaultReq);
        
        Logger::info("FCC timing requirements initialized: 3 requirements registered");
    }
    
    /**
     * @brief Initialize AFD timing requirements per Section 2.1 & 2.2
     */
    static void initializeAFDTimingRequirements(TimingValidation& validator) {
        // AFD-TIME-001: Mode transitions shall complete within 1s
        TimingValidation::TimingRequirement afdModeReq;
        afdModeReq.requirementId = "AFD-TIME-001";
        afdModeReq.componentName = "AutopilotFlightDirector";
        afdModeReq.functionName = "engageMode";
        afdModeReq.maxTimeMs = 1000.0;
        afdModeReq.warningThresholdMs = 800.0; // 80% of limit
        afdModeReq.dal = DesignAssuranceLevel::DAL_B;
        afdModeReq.description = "Mode transitions shall complete within 1 second (Section 2.2)";
        afdModeReq.enabled = true;
        validator.registerRequirement(afdModeReq);
        
        // AFD-TIME-002: Pilot override response within 100ms
        TimingValidation::TimingRequirement afdOverrideReq;
        afdOverrideReq.requirementId = "AFD-TIME-002";
        afdOverrideReq.componentName = "AutopilotFlightDirector";
        afdOverrideReq.functionName = "processInputs";
        afdOverrideReq.maxTimeMs = 100.0;
        afdOverrideReq.warningThresholdMs = 80.0; // 80% of limit
        afdOverrideReq.dal = DesignAssuranceLevel::DAL_A;
        afdOverrideReq.description = "Pilot override shall be recognized within 100ms (Section 2.1)";
        afdOverrideReq.enabled = true;
        validator.registerRequirement(afdOverrideReq);
        
        // AFD-TIME-003: Annunciation timing
        TimingValidation::TimingRequirement afdAnnunciationReq;
        afdAnnunciationReq.requirementId = "AFD-TIME-003";
        afdAnnunciationReq.componentName = "ModeAnnunciationManager";
        afdAnnunciationReq.functionName = "processAnnunciationTiming";
        afdAnnunciationReq.maxTimeMs = 500.0;
        afdAnnunciationReq.warningThresholdMs = 400.0; // 80% of limit
        afdAnnunciationReq.dal = DesignAssuranceLevel::DAL_B;
        afdAnnunciationReq.description = "Mode annunciations must update within 0.5 seconds (Section 2.2)";
        afdAnnunciationReq.enabled = true;
        validator.registerRequirement(afdAnnunciationReq);
        
        Logger::info("AFD timing requirements initialized: 3 requirements registered");
    }
    
    /**
     * @brief Initialize Sensor Interface timing requirements per Section 3.1 & 3.2
     */
    static void initializeSensorTimingRequirements(TimingValidation& validator) {
        // SENS-TIME-001: 40Hz processing requirement
        TimingValidation::TimingRequirement sensorProcessingReq;
        sensorProcessingReq.requirementId = "SENS-TIME-001";
        sensorProcessingReq.componentName = "SensorInterface";
        sensorProcessingReq.functionName = "update";
        sensorProcessingReq.maxTimeMs = 25.0; // 40Hz = 25ms period
        sensorProcessingReq.warningThresholdMs = 20.0; // 80% of limit
        sensorProcessingReq.dal = DesignAssuranceLevel::DAL_A;
        sensorProcessingReq.description = "Sensor data must be processed at minimum 40Hz (Section 3.2)";
        sensorProcessingReq.enabled = true;
        validator.registerRequirement(sensorProcessingReq);
        
        // SENS-TIME-002: 50ms latency requirement
        TimingValidation::TimingRequirement sensorLatencyReq;
        sensorLatencyReq.requirementId = "SENS-TIME-002";
        sensorLatencyReq.componentName = "SensorInterface";
        sensorLatencyReq.functionName = "sensorPipeline";
        sensorLatencyReq.maxTimeMs = 50.0;
        sensorLatencyReq.warningThresholdMs = 40.0; // 80% of limit
        sensorLatencyReq.dal = DesignAssuranceLevel::DAL_A;
        sensorLatencyReq.description = "End-to-end sensor pipeline latency must be < 50ms (Section 3.2)";
        sensorLatencyReq.enabled = true;
        validator.registerRequirement(sensorLatencyReq);
        
        // SENS-TIME-003: 200ms fault detection requirement
        TimingValidation::TimingRequirement sensorFaultReq;
        sensorFaultReq.requirementId = "SENS-TIME-003";
        sensorFaultReq.componentName = "SensorInterface";
        sensorFaultReq.functionName = "faultDetection";
        sensorFaultReq.maxTimeMs = 200.0;
        sensorFaultReq.warningThresholdMs = 160.0; // 80% of limit
        sensorFaultReq.dal = DesignAssuranceLevel::DAL_A;
        sensorFaultReq.description = "Sensor fault detection within 200ms (Section 3.1)";
        sensorFaultReq.enabled = true;
        validator.registerRequirement(sensorFaultReq);
        
        Logger::info("Sensor timing requirements initialized: 3 requirements registered");
    }
    
    /**
     * @brief Initialize FEP timing requirements per Section 4.1 & 4.2
     */
    static void initializeFEPTimingRequirements(TimingValidation& validator) {
        // FEP-TIME-001: Intervention timing requirement
        TimingValidation::TimingRequirement fepInterventionReq;
        fepInterventionReq.requirementId = "FEP-TIME-001";
        fepInterventionReq.componentName = "FlightEnvelopeProtection";
        fepInterventionReq.functionName = "protectCommands";
        fepInterventionReq.maxTimeMs = 200.0;
        fepInterventionReq.warningThresholdMs = 160.0; // 80% of limit
        fepInterventionReq.dal = DesignAssuranceLevel::DAL_A;
        fepInterventionReq.description = "FEP intervention from detection to override within 200ms (Section 4.2)";
        fepInterventionReq.enabled = true;
        validator.registerRequirement(fepInterventionReq);
        
        // FEP-TIME-002: Envelope monitoring timing
        TimingValidation::TimingRequirement fepMonitoringReq;
        fepMonitoringReq.requirementId = "FEP-TIME-002";
        fepMonitoringReq.componentName = "FlightEnvelopeProtection";
        fepMonitoringReq.functionName = "update";
        fepMonitoringReq.maxTimeMs = 50.0;
        fepMonitoringReq.warningThresholdMs = 40.0; // 80% of limit
        fepMonitoringReq.dal = DesignAssuranceLevel::DAL_A;
        fepMonitoringReq.description = "Continuous envelope monitoring within 50ms (Section 4.1)";
        fepMonitoringReq.enabled = true;
        validator.registerRequirement(fepMonitoringReq);
        
        Logger::info("FEP timing requirements initialized: 2 requirements registered");
    }
    
    /**
     * @brief Initialize Stall Protection timing requirements per Section 5.1 & 5.2
     */
    static void initializeStallProtectionTimingRequirements(TimingValidation& validator) {
        // SPS-TIME-001: Stall warning timing requirement
        TimingValidation::TimingRequirement stallWarningReq;
        stallWarningReq.requirementId = "SPS-TIME-001";
        stallWarningReq.componentName = "StallProtectionSystem";
        stallWarningReq.functionName = "updateStickShaker";
        stallWarningReq.maxTimeMs = 100.0; // Fast response for warning
        stallWarningReq.warningThresholdMs = 80.0; // 80% of limit
        stallWarningReq.dal = DesignAssuranceLevel::DAL_A;
        stallWarningReq.description = "Stall warning activation within 100ms (Section 5.2)";
        stallWarningReq.enabled = true;
        validator.registerRequirement(stallWarningReq);
        
        // SPS-TIME-002: Stick pusher activation timing requirement
        TimingValidation::TimingRequirement stallPusherReq;
        stallPusherReq.requirementId = "SPS-TIME-002";
        stallPusherReq.componentName = "StallProtectionSystem";
        stallPusherReq.functionName = "updateStickPusher";
        stallPusherReq.maxTimeMs = 1000.0;
        stallPusherReq.warningThresholdMs = 800.0; // 80% of limit
        stallPusherReq.dal = DesignAssuranceLevel::DAL_A;
        stallPusherReq.description = "Stick pusher activation within 1 second of sustained critical AoA (Section 5.2)";
        stallPusherReq.enabled = true;
        validator.registerRequirement(stallPusherReq);
        
        // SPS-TIME-003: Stall detection timing requirement
        TimingValidation::TimingRequirement stallDetectionReq;
        stallDetectionReq.requirementId = "SPS-TIME-003";
        stallDetectionReq.componentName = "StallProtectionSystem";
        stallDetectionReq.functionName = "update";
        stallDetectionReq.maxTimeMs = 50.0;
        stallDetectionReq.warningThresholdMs = 40.0; // 80% of limit
        stallDetectionReq.dal = DesignAssuranceLevel::DAL_A;
        stallDetectionReq.description = "Stall detection and state update within 50ms (Section 5.1)";
        stallDetectionReq.enabled = true;
        validator.registerRequirement(stallDetectionReq);
        
        Logger::info("Stall Protection timing requirements initialized: 3 requirements registered");
    }
    
    /**
     * @brief Generate comprehensive timing validation report
     */
    static void generateTimingValidationReport(const std::string& filename) {
        auto& validator = TimingValidation::getInstance();
        validator.generateComplianceReport(filename);
        
        // Also generate timing-specific report
        validator.generateTimingReport(filename + "_detailed");
        
        Logger::info("Comprehensive timing validation reports generated: " + filename);
    }
    
    /**
     * @brief Check system-wide timing compliance
     */
    static bool verifySystemTimingCompliance() {
        auto& validator = TimingValidation::getInstance();
        auto systemHealth = validator.getSystemHealth();
        
        Logger::info("System timing compliance check:");
        Logger::info("  Overall compliance rate: " + std::to_string(systemHealth.overallComplianceRate * 100.0) + "%");
        Logger::info("  Total violations: " + std::to_string(systemHealth.totalViolations));
        Logger::info("  Critical violations: " + std::to_string(systemHealth.criticalViolations));
        Logger::info("  System healthy: " + std::string(systemHealth.systemHealthy ? "YES" : "NO"));
        
        return systemHealth.systemHealthy;
    }
};

} // namespace ap
