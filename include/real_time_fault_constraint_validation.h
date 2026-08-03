#pragma once

#include "timing_validation.h"
#include "performance_metrics.h"
#include "error_management.h"
#include "fault_detector.h"
#include "ap_types.h"
#include <chrono>
#include <string>
#include <vector>
#include <map>
#include <functional>
#include <mutex>
#include <atomic>
#include <memory>
#include <queue>

namespace ap {

/**
 * @brief Real-time constraint validation under fault conditions
 * 
 * This framework validates that all autopilot subsystems meet their timing
 * requirements even during fault conditions, per DO-178C DAL A/B requirements.
 * It monitors timing constraints during:
 * - Sensor failures and degraded sensor conditions
 * - Channel redundancy failures (single/dual/triplex degradation)
 * - Processing overload conditions
 * - Environmental stress conditions (high workload scenarios)
 * - Recovery operations from fault states
 */
class RealTimeFaultConstraintValidation {
public:
    // Fault condition types that can affect timing
    enum class FaultCondition {
        NONE,                      // Normal operation
        SENSOR_FAILURE,            // Primary sensor failure
        SENSOR_DEGRADED,           // Sensor operating in degraded mode
        CHANNEL_FAILURE,           // FCC channel failure
        PROCESSING_OVERLOAD,       // High CPU utilization condition
        MEMORY_CONSTRAINT,         // Low memory condition
        COMMUNICATION_FAILURE,     // Inter-subsystem communication failure
        ENVIRONMENTAL_STRESS,      // High turbulence/workload conditions
        RECOVERY_OPERATION,        // System recovering from fault
        MULTIPLE_FAULTS           // Multiple simultaneous faults
    };

    // Fault-specific timing requirement
    struct FaultTimingRequirement {
        std::string requirementId;
        std::string componentName;
        std::string functionName;
        FaultCondition faultCondition;
        double maxTimeMs;           // Maximum allowed time during fault condition
        double normalMaxTimeMs;     // Normal operation max time for comparison
        double degradationFactor;   // Acceptable timing degradation (1.0 = no degradation)
        DesignAssuranceLevel dal;
        std::string description;
        bool enabled;
        
        // Recovery timing requirements
        double maxRecoveryTimeMs;   // Maximum time to recover from fault
        double maxDetectionTimeMs;  // Maximum time to detect the fault condition
    };

    // Real-time measurement during fault conditions
    struct FaultTimingMeasurement {
        std::chrono::high_resolution_clock::time_point startTime;
        std::chrono::high_resolution_clock::time_point endTime;
        double executionTimeMs;
        std::string componentName;
        std::string functionName;
        FaultCondition activeFaultCondition;
        std::vector<FaultCondition> simultaneousFaults;
        bool withinRequirement;
        bool withinDegradedRequirement;
        std::string violationReason;
        size_t iterationCount;
        
        // Fault-specific metrics
        double detectionTimeMs;     // Time to detect fault condition
        double recoveryTimeMs;      // Time to recover from fault
        bool faultDetected;         // Whether fault was properly detected
        bool recoverySuccessful;    // Whether recovery completed successfully
    };

    // Fault timing violation record
    struct FaultTimingViolation {
        std::chrono::system_clock::time_point timestamp;
        std::string requirementId;
        std::string componentName;
        std::string functionName;
        FaultCondition faultCondition;
        double measuredTimeMs;
        double requiredTimeMs;
        double normalRequiredTimeMs;
        double excessTimeMs;
        double degradationFactor;
        DesignAssuranceLevel dal;
        std::string description;
        bool critical;              // Critical timing violation
        bool cascadingFailure;      // Led to cascading system failures
    };

    // System fault timing health metrics
    struct FaultTimingHealth {
        double overallComplianceRate;
        double faultConditionComplianceRate;
        size_t totalViolations;
        size_t criticalViolations;
        size_t faultConditionViolations;
        std::map<FaultCondition, size_t> violationsByFaultType;
        std::map<std::string, size_t> violationsByComponent;
        std::chrono::system_clock::time_point lastUpdateTime;
        bool systemHealthy;
        bool faultRecoveryCapable;  // System can handle expected fault scenarios
    };

    // Fault injection controller for testing
    class FaultInjectionController {
    public:
        struct FaultInjectionScenario {
            std::string scenarioId;
            std::string description;
            FaultCondition faultType;
            std::string targetComponent;
            std::chrono::milliseconds duration;
            std::chrono::milliseconds startDelay;
            double severity;            // 0.0-1.0 severity of fault
            bool active;
            std::chrono::system_clock::time_point startTime;
        };

        void registerScenario(const FaultInjectionScenario& scenario);
        void activateScenario(const std::string& scenarioId);
        void deactivateScenario(const std::string& scenarioId);
        void deactivateAllScenarios();
        
        std::vector<FaultInjectionScenario> getActiveScenarios() const;
        bool isFaultActive(FaultCondition faultType) const;
        double getFaultSeverity(FaultCondition faultType) const;

    private:
        mutable std::mutex scenarioMutex_;
        std::map<std::string, FaultInjectionScenario> scenarios_;
        std::map<FaultCondition, std::vector<std::string>> activeScenariosByType_;
    };

    // Real-time fault timing validator
    class FaultTimingValidator {
    public:
        FaultTimingValidator(const std::string& componentName,
                           const std::string& functionName,
                           RealTimeFaultConstraintValidation* validator);
        ~FaultTimingValidator();

        void setActiveFaultCondition(FaultCondition fault);
        void addSimultaneousFault(FaultCondition fault);
        void recordFaultDetectionTime(double detectionTimeMs);
        void recordRecoveryTime(double recoveryTimeMs);
        void recordPhase(const std::string& phaseName);
        bool isWithinRequirement() const;
        bool isWithinDegradedRequirement() const;

    private:
        std::string componentName_;
        std::string functionName_;
        RealTimeFaultConstraintValidation* validator_;
        std::chrono::high_resolution_clock::time_point startTime_;
        FaultCondition activeFaultCondition_;
        std::vector<FaultCondition> simultaneousFaults_;
        double detectionTimeMs_;
        double recoveryTimeMs_;
        std::map<std::string, double> phaseTimings_;
    };

public:
    static RealTimeFaultConstraintValidation& getInstance();

    // Configuration
    void reset();
    void registerFaultRequirement(const FaultTimingRequirement& requirement);
    void enableFaultRequirement(const std::string& requirementId, bool enable = true);
    void setViolationCallback(std::function<void(const FaultTimingViolation&)> callback);

    // Real-time monitoring
    FaultTimingValidator createFaultValidator(const std::string& componentName,
                                            const std::string& functionName);
    void recordFaultTiming(const FaultTimingMeasurement& measurement);
    bool validateFaultTiming(const std::string& componentName,
                           const std::string& functionName,
                           double executionTimeMs,
                           FaultCondition faultCondition = FaultCondition::NONE);

    // Fault injection for testing
    FaultInjectionController& getFaultInjectionController();
    void enableFaultInjectionMode(bool enable = true);
    bool isFaultInjectionModeEnabled() const;

    // Current fault state management
    void setSystemFaultCondition(FaultCondition fault);
    void addSystemFaultCondition(FaultCondition fault);
    void clearSystemFaultCondition(FaultCondition fault);
    void clearAllSystemFaultConditions();
    std::vector<FaultCondition> getCurrentFaultConditions() const;

    // Health monitoring and reporting
    FaultTimingHealth getFaultTimingHealth() const;
    std::vector<FaultTimingViolation> getFaultViolations(
        FaultCondition faultCondition = FaultCondition::NONE) const;
    bool isSystemFaultRecoveryCapable() const;
    bool isComponentFaultTolerant(const std::string& componentName) const;

    // DO-178C compliance reporting
    void generateFaultComplianceReport(const std::string& filename) const;
    void generateFaultTimingReport(const std::string& filename) const;
    void exportFaultViolationLog(const std::string& filename) const;

    // System requirements initialization
    static void initializeAllFaultRequirements(RealTimeFaultConstraintValidation& validator);

    // Fault condition utilities (public for use by related classes)
    std::string faultConditionToString(FaultCondition fault) const;

private:
    RealTimeFaultConstraintValidation();
    ~RealTimeFaultConstraintValidation() = default;
    RealTimeFaultConstraintValidation(const RealTimeFaultConstraintValidation&) = delete;
    RealTimeFaultConstraintValidation& operator=(const RealTimeFaultConstraintValidation&) = delete;

    void checkFaultRequirement(FaultTimingMeasurement& measurement);
    void updateFaultStatistics(const FaultTimingMeasurement& measurement);
    void reportFaultViolation(const FaultTimingViolation& violation);
    void cleanupOldFaultMeasurements();

    double calculateExpectedDegradation(FaultCondition fault) const;
    bool isCriticalFaultCombination(const std::vector<FaultCondition>& faults) const;

    mutable std::mutex dataMutex_;
    std::map<std::string, FaultTimingRequirement> faultRequirements_;
    std::map<std::string, std::vector<FaultTimingMeasurement>> faultMeasurements_;
    std::vector<FaultTimingViolation> faultViolations_;
    
    // Current system fault state
    std::vector<FaultCondition> currentSystemFaults_;
    std::atomic<bool> faultInjectionModeEnabled_;
    std::unique_ptr<FaultInjectionController> faultInjectionController_;
    
    // Callbacks and monitoring
    std::function<void(const FaultTimingViolation&)> faultViolationCallback_;
    
    // Integration with existing validation
    TimingValidation& timingValidator_;
    PerformanceMetricsManager& metricsManager_;
};

// =============================================================================
// SPECIFIC FAULT CONSTRAINT VALIDATORS
// =============================================================================

using FaultCondition = RealTimeFaultConstraintValidation::FaultCondition;

/**
 * @brief FCC fault timing validation - 20ms cycle + 40ms loop under faults
 */
class FCCFaultTimingValidation {
public:
    struct FCCFaultTimingBreakdown {
        double normalCycleTime;
        double faultCycleTime;
        double normalLoopDelay;
        double faultLoopDelay;
        FaultCondition activeFault;
        bool cycleTimeCompliant;
        bool loopDelayCompliant;
        bool degradedModeCompliant;
        double channelFailoverTimeMs;
        double faultDetectionTimeMs;
        double faultRecoveryTimeMs;
    };

    static void initialize();
    static void validateFaultCycleTime(double cycleTimeMs, FaultCondition fault);
    static void validateFaultLoopDelay(double loopDelayMs, FaultCondition fault);
    static void recordChannelFailover(double failoverTimeMs);
    static FCCFaultTimingBreakdown getLatestFaultBreakdown();
    static bool isFaultTimingCompliant();

private:
    static std::mutex faultBreakdownMutex_;
    static FCCFaultTimingBreakdown latestFaultBreakdown_;
    static std::atomic<size_t> faultViolations_;
};

/**
 * @brief FEP fault timing validation - 200ms intervention under faults
 */
class FEPFaultTimingValidation {
public:
    struct FEPFaultInterventionTiming {
        std::string envelopeParameter;
        double normalInterventionTimeMs;
        double faultInterventionTimeMs;
        FaultCondition activeFault;
        bool interventionCompliant;
        bool degradedModeCompliant;
        double faultDetectionTimeMs;
        double envelopeRecoveryTimeMs;
    };

    static void initialize();
    static void validateFaultIntervention(const FEPFaultInterventionTiming& timing);
    static bool isFaultInterventionCompliant();
    static std::vector<FEPFaultInterventionTiming> getFaultInterventionHistory();

private:
    static std::mutex fepFaultMutex_;
    static std::vector<FEPFaultInterventionTiming> faultInterventionHistory_;
    static std::atomic<size_t> faultInterventionViolations_;
};

/**
 * @brief Sensor fault timing validation - 50ms pipeline + 200ms fault detection
 */
class SensorFaultTimingValidation {
public:
    struct SensorFaultTiming {
        std::string sensorType;
        double normalProcessingTimeMs;
        double faultProcessingTimeMs;
        double normalLatencyMs;
        double faultLatencyMs;
        double faultDetectionTimeMs;
        FaultCondition sensorFault;
        bool processingCompliant;
        bool latencyCompliant;
        bool faultDetectionCompliant;
        bool redundancySwitchSuccessful;
        double redundancySwitchTimeMs;
    };

    static void initialize();
    static void validateSensorFaultTiming(const SensorFaultTiming& timing);
    static bool isSensorFaultTimingCompliant(const std::string& sensorType = "");
    static std::vector<SensorFaultTiming> getSensorFaultHistory();

private:
    static std::mutex sensorFaultMutex_;
    static std::map<std::string, std::vector<SensorFaultTiming>> sensorFaultHistory_;
    static std::atomic<size_t> sensorFaultViolations_;
};

/**
 * @brief Stall protection fault timing validation - 1s pusher + warning under faults
 */
class StallProtectionFaultTimingValidation {
public:
    struct StallProtectionFaultTiming {
        double normalWarningTimeMs;
        double faultWarningTimeMs;
        double normalPusherTimeMs;
        double faultPusherTimeMs;
        FaultCondition activeFault;
        bool warningCompliant;
        bool pusherCompliant;
        bool degradedModeCompliant;
        double aoaFaultDetectionTimeMs;
        double stallRecoveryTimeMs;
    };

    static void initialize();
    static void validateStallProtectionFaultTiming(const StallProtectionFaultTiming& timing);
    static bool isStallProtectionFaultCompliant();
    static std::vector<StallProtectionFaultTiming> getStallFaultHistory();

private:
    static std::mutex stallFaultMutex_;
    static std::vector<StallProtectionFaultTiming> stallFaultHistory_;
    static std::atomic<size_t> stallFaultViolations_;
};

// Convenience macros for fault timing validation
#define VALIDATE_FAULT_TIMING(component, function, fault_condition) \
    RealTimeFaultConstraintValidation::FaultTimingValidator _fault_validator(component, function, \
        &RealTimeFaultConstraintValidation::getInstance()); \
    _fault_validator.setActiveFaultCondition(fault_condition)

#define VALIDATE_FCC_FAULT_CYCLE_TIME(time_ms, fault) \
    FCCFaultTimingValidation::validateFaultCycleTime(time_ms, fault)

#define VALIDATE_FCC_FAULT_LOOP_DELAY(delay_ms, fault) \
    FCCFaultTimingValidation::validateFaultLoopDelay(delay_ms, fault)

#define VALIDATE_FEP_FAULT_INTERVENTION(parameter, normal_time, fault_time, fault) \
    FEPFaultTimingValidation::validateFaultIntervention({parameter, normal_time, fault_time, \
        fault, (fault_time <= 200.0), (fault_time <= 300.0), 0.0, 0.0})

#define VALIDATE_SENSOR_FAULT_PROCESSING(sensor_type, normal_time, fault_time, fault) \
    SensorFaultTimingValidation::validateSensorFaultTiming({sensor_type, normal_time, fault_time, \
        0.0, 0.0, 0.0, fault, true, true, true, true, 0.0})

#define VALIDATE_STALL_FAULT_WARNING(normal_time, fault_time, fault) \
    StallProtectionFaultTimingValidation::validateStallProtectionFaultTiming({normal_time, fault_time, \
        0.0, 0.0, fault, true, true, true, 0.0, 0.0})

} // namespace ap
