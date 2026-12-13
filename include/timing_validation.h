#pragma once

#include <chrono>
#include <string>
#include <vector>
#include <map>
#include <functional>
#include <mutex>
#include <atomic>
#include <memory>
#include "fcc_safety_event_recorder.h"
#include "certification.h"
#include "timing_analysis_tools.h"
#include "performance_measurement_tools.h"
#include "ap_types.h"

namespace ap {

/**
 * @brief Comprehensive timing validation framework for DO-178C compliance
 * 
 * This class provides real-time timing validation for all autopilot system components
 * per the detailed requirements specification. It monitors critical timing constraints
 * and generates compliance reports for certification.
 */
class TimingValidation {
public:
    // Critical timing requirement definitions per specification
    struct TimingRequirement {
        std::string requirementId;
        std::string componentName;
        std::string functionName;
        double maxTimeMs;           // Maximum allowed time in milliseconds
        double warningThresholdMs;  // Warning threshold (typically 80% of max)
        DesignAssuranceLevel dal;
        std::string description;
        bool enabled;
        bool warning_only = false;
    };

    // Real-time timing measurement
    struct TimingMeasurement {
        std::chrono::high_resolution_clock::time_point startTime;
        std::chrono::high_resolution_clock::time_point endTime;
        double executionTimeMs;
        std::string componentName;
        std::string functionName;
        bool withinRequirement;
        std::string violationReason;
        size_t iterationCount;
    };

    // Timing violation record
    struct TimingViolation {
        std::chrono::system_clock::time_point timestamp;
        std::string requirementId;
        std::string componentName;
        std::string functionName;
        double measuredTimeMs;
        double requiredTimeMs;
        double excessTimeMs;
        DesignAssuranceLevel dal;
        std::string description;
        bool critical;
        bool warning_only = false;
    };

    // Component timing statistics
    struct ComponentTimingStats {
        std::string componentName;
        size_t totalMeasurements;
        double minTimeMs;
        double maxTimeMs;
        double avgTimeMs;
        double worstCaseTimeMs;
        double standardDeviation;
        size_t violationCount;
        double violationRate;
        std::vector<TimingViolation> violations;
    };

    // System-wide timing health
    struct SystemTimingHealth {
        double overallComplianceRate;
        size_t totalViolations;
        size_t criticalViolations;
        std::map<std::string, ComponentTimingStats> componentStats;
        std::chrono::system_clock::time_point lastUpdateTime;
        bool systemHealthy;
    };

    // Timing validator for specific functions
    class FunctionTimingValidator {
    public:
        FunctionTimingValidator(const std::string& componentName,
                              const std::string& functionName,
                              TimingValidation* validator);
        ~FunctionTimingValidator();

        void recordPhase(const std::string& phaseName);
        void recordMetric(const std::string& metricName, double value);
        bool isWithinRequirement() const;

    private:
        std::string componentName_;
        std::string functionName_;
        TimingValidation* validator_;
        std::chrono::high_resolution_clock::time_point startTime_;
        std::map<std::string, double> phaseTimings_;
        std::map<std::string, double> metrics_;
    };

public:
    static TimingValidation& getInstance();

    // Configuration
    void registerRequirement(const TimingRequirement& requirement);
    void reset();
    void enableRequirement(const std::string& requirementId, bool enable = true);
    void setViolationCallback(std::function<void(const TimingViolation&)> callback);

    // Real-time monitoring
    FunctionTimingValidator createValidator(const std::string& componentName,
                                          const std::string& functionName);
    void recordTiming(const TimingMeasurement& measurement);
    bool validateTiming(const std::string& componentName,
                       const std::string& functionName,
                       double executionTimeMs);

    // Reporting and analysis
    ComponentTimingStats getComponentStats(const std::string& componentName) const;
    SystemTimingHealth getSystemHealth() const;
    std::vector<TimingViolation> getViolations(const std::string& componentName = "") const;
    bool isSystemCompliant() const;

    // DO-178C compliance reporting
    void generateComplianceReport(const std::string& filename) const;
    void generateTimingReport(const std::string& filename) const;
    void exportViolationLog(const std::string& filename) const;

    // Real-time monitoring control
    void enableRealTimeMonitoring(bool enable = true);
    void setMonitoringPeriod(std::chrono::milliseconds period);

    // System timing requirements initialization
    static void initializeFCCRequirements(TimingValidation& validator);
    static void initializeAFDRequirements(TimingValidation& validator);
    static void initializeSensorRequirements(TimingValidation& validator);
    static void initializeFEPRequirements(TimingValidation& validator);
    static void initializeStallProtectionRequirements(TimingValidation& validator);

private:
    TimingValidation();
    ~TimingValidation() = default;
    TimingValidation(const TimingValidation&) = delete;
    TimingValidation& operator=(const TimingValidation&) = delete;

    const TimingRequirement* findRequirementLocked(const std::string& componentName,
                                                  const std::string& functionName) const;
    void updateStatistics(const TimingMeasurement& measurement, bool withinRequirement);
    static void logViolation(const TimingViolation& violation);

    mutable std::mutex dataMutex_;
    std::map<std::string, TimingRequirement> requirements_;
    std::map<std::string, ComponentTimingStats> componentStats_;
    std::vector<TimingViolation> violations_;

    std::atomic<bool> realTimeMonitoringEnabled_;
    std::chrono::milliseconds monitoringPeriod_;
    std::function<void(const TimingViolation&)> violationCallback_;
    
    // Integration with existing tools
    TimingAnalysisTools& timingTools_;
    PerformanceMeasurementTools& perfTools_;
};

// =============================================================================
// FCC TIMING VALIDATION (Section 1.2 & 1.3 Requirements)
// =============================================================================

/**
 * @brief FCC-specific timing validation for 20ms cycle time and 40ms total loop delay
 */
class FCCTimingValidation {
public:
    // FCC timing breakdown structure
    struct FCCTimingBreakdown {
        double sensorReadTime;
        double dataValidationTime;
        double controlLawComputationTime;
        double actuatorCommandTime;
        double healthMonitoringTime;
        double crossChannelCheckTime;
        double totalCycleTime;
        double totalLoopDelay;
        bool cycleTimeCompliant;
        bool loopDelayCompliant;
        bool loopDelayMeasured = false;
        TimePoint sensorInputTime{};
    };

    static void initialize();
    static void validateCycleTime(double cycleTimeMs);
    static void validateLoopDelay(double loopDelayMs);
    static void recordTimingBreakdown(const FCCTimingBreakdown& breakdown);
    static FCCTimingBreakdown getLatestBreakdown();
    static bool tryReadMonitoringEvent(FCCSafetyEvent& event) noexcept;
    static uint64_t getDroppedMonitoringEventCount() noexcept;
    static uint64_t getDroppedBreakdownCount() noexcept;
    static bool isCycleTimeCompliant();
    static bool isLoopDelayCompliant();
    
    // Real-time violation detection
    static void enableContinuousMonitoring(bool enable = true);
    static size_t getViolationCount();
    static void resetViolationCount();

private:
    static std::atomic<bool> continuousMonitoringEnabled_;
    static std::atomic<size_t> cycleTimeViolations_;
    static std::atomic<size_t> loopDelayViolations_;
    static std::atomic<bool> cycleTimeEventLatched_;
    static std::atomic<bool> loopDelayEventLatched_;
    static std::atomic_flag breakdownWriter_;
    static std::atomic<uint64_t> breakdownSequence_;
    static std::atomic<uint64_t> breakdownValues_[9];
    static std::atomic<TimePoint::duration::rep> sensorInputTicks_;
    static std::atomic<uint64_t> droppedBreakdownCount_;
    static FCCSafetyEventRecorder monitoringEvents_;
};

// =============================================================================
// FLIGHT DIRECTOR TIMING VALIDATION (Section 2.1 & 2.2 Requirements)
// =============================================================================

/**
 * @brief Flight Director timing validation for mode transitions and annunciations
 */
class AFDTimingValidation {
public:
    // Mode transition timing structure
    struct ModeTransitionTiming {
        AutopilotMode fromMode;
        AutopilotMode toMode;
        double transitionTimeMs;
        double annunciationTimeMs;
        bool transitionCompliant;
        bool annunciationCompliant;
        std::chrono::system_clock::time_point timestamp;
    };

    // Pilot override timing structure
    struct PilotOverrideTiming {
        double detectionTimeMs;
        double responseTimeMs;
        bool withinRequirement;
        std::chrono::system_clock::time_point timestamp;
    };

    static void initialize();
    static void validateModeTransition(const ModeTransitionTiming& timing);
    static void validatePilotOverride(const PilotOverrideTiming& timing);
    static void validateAnnunciation(double annunciationTimeMs);
    
    static std::vector<ModeTransitionTiming> getTransitionHistory();
    static std::vector<PilotOverrideTiming> getOverrideHistory();
    static bool isTransitionTimingCompliant();
    static bool isOverrideTimingCompliant();

private:
    static std::mutex transitionMutex_;
    static std::vector<ModeTransitionTiming> transitionHistory_;
    static std::vector<PilotOverrideTiming> overrideHistory_;
    static std::atomic<size_t> transitionViolations_;
    static std::atomic<size_t> overrideViolations_;
};

// =============================================================================
// SENSOR INTERFACE TIMING VALIDATION (Section 3.1 & 3.2 Requirements)
// =============================================================================

/**
 * @brief Sensor interface timing validation for 40Hz processing and fault detection
 */
class BasicSensorTimingValidation {
public:
    // Sensor processing timing structure
    struct SensorProcessingTiming {
        std::string sensorType;
        double processingTimeMs;
        double latencyMs;
        double faultDetectionTimeMs;
        bool processingCompliant;
        bool latencyCompliant;
        bool faultDetectionCompliant;
        std::chrono::system_clock::time_point timestamp;
    };

    static void initialize();
    static void validateProcessingTime(const std::string& sensorType, double processingTimeMs);
    static void validateLatency(const std::string& sensorType, double latencyMs);
    static void validateFaultDetection(const std::string& sensorType, double faultDetectionTimeMs);
    static void recordSensorTiming(const SensorProcessingTiming& timing);
    
    static std::vector<SensorProcessingTiming> getSensorTimingHistory(const std::string& sensorType = "");
    static bool isProcessingCompliant(const std::string& sensorType = "");
    static bool isLatencyCompliant(const std::string& sensorType = "");
    static bool isFaultDetectionCompliant(const std::string& sensorType = "");

private:
    static std::mutex sensorMutex_;
    static std::map<std::string, std::vector<SensorProcessingTiming>> sensorTimingHistory_;
    static std::atomic<size_t> processingViolations_;
    static std::atomic<size_t> latencyViolations_;
    static std::atomic<size_t> faultDetectionViolations_;
};

// =============================================================================
// FEP TIMING VALIDATION (Section 4.1 & 4.2 Requirements)
// =============================================================================

/**
 * @brief Flight Envelope Protection timing validation for 200ms intervention
 */
class FEPTimingValidation {
public:
    // FEP intervention timing structure
    struct FEPInterventionTiming {
        std::string envelopeParameter;
        double detectionTimeMs;
        double interventionTimeMs;
        double totalResponseTimeMs;
        bool interventionCompliant;
        std::chrono::system_clock::time_point timestamp;
    };

    static void initialize();
    static void validateIntervention(const FEPInterventionTiming& timing);
    static void recordDetectionTime(const std::string& parameter, double detectionTimeMs);
    static void recordInterventionTime(const std::string& parameter, double interventionTimeMs);
    
    static std::vector<FEPInterventionTiming> getInterventionHistory();
    static bool isInterventionTimingCompliant();
    static double getAverageInterventionTime();

private:
    static std::mutex fepMutex_;
    static std::vector<FEPInterventionTiming> interventionHistory_;
    static std::atomic<size_t> interventionViolations_;
};

// =============================================================================
// STALL PROTECTION TIMING VALIDATION (Section 5.1 & 5.2 Requirements)
// =============================================================================

/**
 * @brief Stall Protection timing validation for warnings and pusher activation
 */
class StallProtectionTimingValidation {
public:
    // Stall protection timing structure
    struct StallProtectionTiming {
        double warningTimeMs;
        double pusherActivationTimeMs;
        bool warningCompliant;
        bool pusherCompliant;
        std::chrono::system_clock::time_point timestamp;
    };

    static void initialize();
    static void validateWarningTime(double warningTimeMs);
    static void validatePusherActivation(double pusherActivationTimeMs);
    static void recordStallProtectionTiming(const StallProtectionTiming& timing);
    
    static std::vector<StallProtectionTiming> getTimingHistory();
    static bool isWarningTimingCompliant();
    static bool isPusherTimingCompliant();

private:
    static std::mutex stallMutex_;
    static std::vector<StallProtectionTiming> timingHistory_;
    static std::atomic<size_t> warningViolations_;
    static std::atomic<size_t> pusherViolations_;
};

// Convenience macros for timing validation
#define VALIDATE_FCC_TIMING(component, function) \
    TimingValidation::FunctionTimingValidator _validator(component, function, &TimingValidation::getInstance())

#define VALIDATE_FCC_CYCLE_TIME(time_ms) \
    FCCTimingValidation::validateCycleTime(time_ms)

#define VALIDATE_FCC_LOOP_DELAY(delay_ms) \
    FCCTimingValidation::validateLoopDelay(delay_ms)

#define VALIDATE_AFD_MODE_TRANSITION(from_mode, to_mode, transition_time, annunciation_time) \
    AFDTimingValidation::validateModeTransition({from_mode, to_mode, transition_time, annunciation_time, \
        transition_time <= 1000.0, annunciation_time <= 500.0, std::chrono::system_clock::now()})

#define VALIDATE_AFD_PILOT_OVERRIDE(detection_time, response_time) \
    AFDTimingValidation::validatePilotOverride({detection_time, response_time, \
        response_time <= 100.0, std::chrono::system_clock::now()})

#define VALIDATE_SENSOR_PROCESSING(sensor_type, processing_time) \
    BasicSensorTimingValidation::validateProcessingTime(sensor_type, processing_time)

#define VALIDATE_SENSOR_LATENCY(sensor_type, latency) \
    BasicSensorTimingValidation::validateLatency(sensor_type, latency)

#define VALIDATE_SENSOR_FAULT_DETECTION(sensor_type, fault_time) \
    BasicSensorTimingValidation::validateFaultDetection(sensor_type, fault_time)

#define VALIDATE_FEP_INTERVENTION(parameter, detection_time, intervention_time) \
    FEPTimingValidation::validateIntervention({parameter, detection_time, intervention_time, \
        detection_time + intervention_time, (detection_time + intervention_time) <= 200.0, \
        std::chrono::system_clock::now()})

#define VALIDATE_STALL_WARNING(warning_time) \
    StallProtectionTimingValidation::validateWarningTime(warning_time)

#define VALIDATE_STALL_PUSHER(pusher_time) \
    StallProtectionTimingValidation::validatePusherActivation(pusher_time)

} // namespace ap
