#include "timing_validation.h"
#include "logger.h"
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <fstream>
#include <cmath>

namespace ap {

// =============================================================================
// TimingValidation Implementation
// =============================================================================

TimingValidation::TimingValidation()
    : realTimeMonitoringEnabled_(false)
    , monitoringPeriod_(std::chrono::milliseconds(100))
    , timingTools_(TimingAnalysisTools::getInstance())
    , perfTools_(PerformanceMeasurementTools::getInstance()) {
}

TimingValidation& TimingValidation::getInstance() {
    static TimingValidation instance;
    return instance;
}

void TimingValidation::registerRequirement(const TimingRequirement& requirement) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    requirements_[requirement.requirementId] = requirement;
    
    // Also register with timing analysis tools
    TimingAnalysisTools::TimingRequirement timingReq;
    timingReq.requirementId = requirement.requirementId;
    timingReq.functionName = requirement.functionName;
    timingReq.type = TimingAnalysisTools::TimingRequirementType::WORST_CASE_EXECUTION_TIME;
    timingReq.threshold = requirement.maxTimeMs;
    timingReq.safetyMargin = 0.2; // 20% safety margin
    timingReq.dal = requirement.dal;
    timingReq.rationale = requirement.description;
    
    timingTools_.registerTimingRequirement(timingReq);
    
    Logger::info("Registered timing requirement: " + requirement.requirementId + 
             " for " + requirement.componentName + "::" + requirement.functionName +
             " (max: " + std::to_string(requirement.maxTimeMs) + "ms)");
}

TimingValidation::FunctionTimingValidator::FunctionTimingValidator(
    const std::string& componentName,
    const std::string& functionName,
    TimingValidation* validator)
    : componentName_(componentName)
    , functionName_(functionName)
    , validator_(validator)
    , startTime_(std::chrono::high_resolution_clock::now()) {
}

TimingValidation::FunctionTimingValidator::~FunctionTimingValidator() {
    auto endTime = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        endTime - startTime_).count() / 1000.0;
    
    if (validator_) {
        TimingMeasurement measurement;
        measurement.startTime = startTime_;
        measurement.endTime = endTime;
        measurement.executionTimeMs = duration;
        measurement.componentName = componentName_;
        measurement.functionName = functionName_;
        measurement.iterationCount = 1;
        
        validator_->recordTiming(measurement);
    }
}

void TimingValidation::FunctionTimingValidator::recordPhase(const std::string& phaseName) {
    auto now = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        now - startTime_).count() / 1000.0;
    phaseTimings_[phaseName] = duration;
}

void TimingValidation::FunctionTimingValidator::recordMetric(const std::string& metricName, double value) {
    metrics_[metricName] = value;
}

bool TimingValidation::FunctionTimingValidator::isWithinRequirement() const {
    auto endTime = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        endTime - startTime_).count() / 1000.0;
    
    return validator_->validateTiming(componentName_, functionName_, duration);
}

TimingValidation::FunctionTimingValidator TimingValidation::createValidator(
    const std::string& componentName, const std::string& functionName) {
    return FunctionTimingValidator(componentName, functionName, this);
}

void TimingValidation::recordTiming(const TimingMeasurement& measurement) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    
    std::string key = measurement.componentName + "::" + measurement.functionName;
    measurements_[key].push_back(measurement);
    
    // Check against requirements
    TimingMeasurement mutableMeasurement = measurement;
    checkRequirement(mutableMeasurement);
    
    // Update statistics
    updateStatistics(mutableMeasurement);
    
    // Cleanup old measurements periodically
    static size_t callCount = 0;
    if (++callCount % 1000 == 0) {
        cleanupOldMeasurements();
    }
}

bool TimingValidation::validateTiming(const std::string& componentName,
                                    const std::string& functionName,
                                    double executionTimeMs) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    
    std::string key = componentName + "::" + functionName;
    
    // Find matching requirement
    for (const auto& [reqId, req] : requirements_) {
        if (req.componentName == componentName && req.functionName == functionName && req.enabled) {
            return executionTimeMs <= req.maxTimeMs;
        }
    }
    
    // No requirement found - assume compliant
    return true;
}

void TimingValidation::checkRequirement(TimingMeasurement& measurement) {
    // Find matching requirement
    for (const auto& [reqId, req] : requirements_) {
        if (req.componentName == measurement.componentName && 
            req.functionName == measurement.functionName && req.enabled) {
            
            measurement.withinRequirement = measurement.executionTimeMs <= req.maxTimeMs;
            
            if (!measurement.withinRequirement) {
                // Record violation
                TimingViolation violation;
                violation.timestamp = std::chrono::system_clock::now();
                violation.requirementId = reqId;
                violation.componentName = measurement.componentName;
                violation.functionName = measurement.functionName;
                violation.measuredTimeMs = measurement.executionTimeMs;
                violation.requiredTimeMs = req.maxTimeMs;
                violation.excessTimeMs = measurement.executionTimeMs - req.maxTimeMs;
                violation.dal = req.dal;
                violation.description = req.description;
                violation.critical = (req.dal == DesignAssuranceLevel::DAL_A);
                
                measurement.violationReason = "Execution time " + 
                    std::to_string(measurement.executionTimeMs) + "ms exceeds requirement " +
                    std::to_string(req.maxTimeMs) + "ms";
                
                reportViolation(violation);
            }
            break;
        }
    }
}

void TimingValidation::updateStatistics(const TimingMeasurement& measurement) {
    std::string componentName = measurement.componentName;
    
    auto& stats = componentStats_[componentName];
    stats.componentName = componentName;
    stats.totalMeasurements++;
    
    // Update min/max/avg
    if (stats.totalMeasurements == 1) {
        stats.minTimeMs = measurement.executionTimeMs;
        stats.maxTimeMs = measurement.executionTimeMs;
        stats.avgTimeMs = measurement.executionTimeMs;
    } else {
        stats.minTimeMs = std::min(stats.minTimeMs, measurement.executionTimeMs);
        stats.maxTimeMs = std::max(stats.maxTimeMs, measurement.executionTimeMs);
        stats.avgTimeMs = ((stats.avgTimeMs * (stats.totalMeasurements - 1)) + 
                          measurement.executionTimeMs) / stats.totalMeasurements;
    }
    
    // Update worst case
    stats.worstCaseTimeMs = std::max(stats.worstCaseTimeMs, measurement.executionTimeMs);
    
    // Count violations
    if (!measurement.withinRequirement) {
        stats.violationCount++;
    }
    
    // Calculate violation rate
    stats.violationRate = static_cast<double>(stats.violationCount) / stats.totalMeasurements;
}

void TimingValidation::reportViolation(const TimingViolation& violation) {
    violations_.push_back(violation);
    
    // Add to component statistics
    auto& stats = componentStats_[violation.componentName];
    stats.violations.push_back(violation);
    
    // Call violation callback if set
    if (violationCallback_) {
        violationCallback_(violation);
    }
    
    // Log the violation
    std::string severity = violation.critical ? "CRITICAL" : "WARNING";
    Logger::error("TIMING VIOLATION [" + severity + "] " + violation.requirementId + 
              ": " + violation.componentName + "::" + violation.functionName +
              " took " + std::to_string(violation.measuredTimeMs) + "ms (limit: " +
              std::to_string(violation.requiredTimeMs) + "ms, excess: " +
              std::to_string(violation.excessTimeMs) + "ms)");
}

TimingValidation::ComponentTimingStats TimingValidation::getComponentStats(
    const std::string& componentName) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    auto it = componentStats_.find(componentName);
    if (it != componentStats_.end()) {
        return it->second;
    }
    return ComponentTimingStats{};
}

TimingValidation::SystemTimingHealth TimingValidation::getSystemHealth() const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    
    SystemTimingHealth health;
    health.lastUpdateTime = std::chrono::system_clock::now();
    health.componentStats = componentStats_;
    health.totalViolations = violations_.size();
    
    // Count critical violations
    health.criticalViolations = std::count_if(violations_.begin(), violations_.end(),
        [](const TimingViolation& v) { return v.critical; });
    
    // Calculate overall compliance rate
    size_t totalMeasurements = 0;
    size_t totalViolationCount = 0;
    
    for (const auto& [name, stats] : componentStats_) {
        totalMeasurements += stats.totalMeasurements;
        totalViolationCount += stats.violationCount;
    }
    
    if (totalMeasurements > 0) {
        health.overallComplianceRate = 1.0 - (static_cast<double>(totalViolationCount) / totalMeasurements);
    } else {
        health.overallComplianceRate = 1.0;
    }
    
    // System is healthy if compliance rate > 95% and no critical violations
    health.systemHealthy = (health.overallComplianceRate > 0.95) && (health.criticalViolations == 0);
    
    return health;
}

void TimingValidation::generateComplianceReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        Logger::error("Failed to open timing compliance report file: " + filename);
        return;
    }
    
    auto health = getSystemHealth();
    
    report << "=== DO-178C Timing Compliance Report ===\n";
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n";
    report << "Overall Compliance Rate: " << (health.overallComplianceRate * 100.0) << "%\n";
    report << "System Health: " << (health.systemHealthy ? "HEALTHY" : "UNHEALTHY") << "\n";
    report << "Total Violations: " << health.totalViolations << "\n";
    report << "Critical Violations: " << health.criticalViolations << "\n\n";
    
    report << "=== Component Statistics ===\n";
    for (const auto& [name, stats] : health.componentStats) {
        report << "Component: " << name << "\n";
        report << "  Total Measurements: " << stats.totalMeasurements << "\n";
        report << "  Min Time: " << std::fixed << std::setprecision(3) << stats.minTimeMs << " ms\n";
        report << "  Max Time: " << stats.maxTimeMs << " ms\n";
        report << "  Avg Time: " << stats.avgTimeMs << " ms\n";
        report << "  Worst Case: " << stats.worstCaseTimeMs << " ms\n";
        report << "  Violations: " << stats.violationCount << " (" << 
                  (stats.violationRate * 100.0) << "%)\n\n";
    }
    
    report << "=== Requirement Compliance ===\n";
    for (const auto& [reqId, req] : requirements_) {
        report << "Requirement: " << reqId << "\n";
        report << "  Component: " << req.componentName << "\n";
        report << "  Function: " << req.functionName << "\n";
        report << "  Max Time: " << req.maxTimeMs << " ms\n";
        report << "  DAL: " << static_cast<int>(req.dal) << "\n";
        report << "  Enabled: " << (req.enabled ? "YES" : "NO") << "\n";
        report << "  Description: " << req.description << "\n\n";
    }
    
    report.close();
    Logger::info("Timing compliance report generated: " + filename);
}

// =============================================================================
// FCC Timing Validation Implementation
// =============================================================================

std::atomic<bool> FCCTimingValidation::continuousMonitoringEnabled_{false};
std::atomic<size_t> FCCTimingValidation::cycleTimeViolations_{0};
std::atomic<size_t> FCCTimingValidation::loopDelayViolations_{0};
std::mutex FCCTimingValidation::breakdownMutex_;
FCCTimingValidation::FCCTimingBreakdown FCCTimingValidation::latestBreakdown_{};

void FCCTimingValidation::initialize() {
    auto& validator = TimingValidation::getInstance();
    
    // FCC-TIME-001: FCC cycle time shall not exceed 20ms (Section 1.2)
    TimingValidation::TimingRequirement cycleTimeReq;
    cycleTimeReq.requirementId = "FCC-TIME-001";
    cycleTimeReq.componentName = "FlightControlComputer";
    cycleTimeReq.functionName = "controlLoop";
    cycleTimeReq.maxTimeMs = 20.0;
    cycleTimeReq.warningThresholdMs = 16.0; // 80% of max
    cycleTimeReq.dal = DesignAssuranceLevel::DAL_A;
    cycleTimeReq.description = "FCC cycle time shall not exceed 20ms per Section 1.2";
    cycleTimeReq.enabled = true;
    validator.registerRequirement(cycleTimeReq);
    
    // FCC-TIME-002: Total loop delay shall not exceed 40ms (Section 1.2)
    TimingValidation::TimingRequirement loopDelayReq;
    loopDelayReq.requirementId = "FCC-TIME-002";
    loopDelayReq.componentName = "FlightControlComputer";
    loopDelayReq.functionName = "sensorToActuatorLoop";
    loopDelayReq.maxTimeMs = 40.0;
    loopDelayReq.warningThresholdMs = 32.0; // 80% of max
    loopDelayReq.dal = DesignAssuranceLevel::DAL_A;
    loopDelayReq.description = "Total loop delay from sensor input to actuator command shall not exceed 40ms";
    loopDelayReq.enabled = true;
    validator.registerRequirement(loopDelayReq);
    
    Logger::info("FCCTimingValidation initialized with DO-178C requirements");
}

void FCCTimingValidation::validateCycleTime(double cycleTimeMs) {
    if (cycleTimeMs > 20.0) {
        cycleTimeViolations_++;
        Logger::error("FCC cycle time violation: " + std::to_string(cycleTimeMs) + "ms > 20ms limit");
    }
    
    if (continuousMonitoringEnabled_) {
        auto& validator = TimingValidation::getInstance();
        TimingValidation::TimingMeasurement measurement;
        measurement.startTime = std::chrono::high_resolution_clock::now() - 
                              std::chrono::microseconds(static_cast<long>(cycleTimeMs * 1000));
        measurement.endTime = std::chrono::high_resolution_clock::now();
        measurement.executionTimeMs = cycleTimeMs;
        measurement.componentName = "FlightControlComputer";
        measurement.functionName = "controlLoop";
        measurement.iterationCount = 1;
        validator.recordTiming(measurement);
    }
}

void FCCTimingValidation::validateLoopDelay(double loopDelayMs) {
    if (loopDelayMs > 40.0) {
        loopDelayViolations_++;
        Logger::error("FCC loop delay violation: " + std::to_string(loopDelayMs) + "ms > 40ms limit");
    }
    
    if (continuousMonitoringEnabled_) {
        auto& validator = TimingValidation::getInstance();
        TimingValidation::TimingMeasurement measurement;
        measurement.startTime = std::chrono::high_resolution_clock::now() - 
                              std::chrono::microseconds(static_cast<long>(loopDelayMs * 1000));
        measurement.endTime = std::chrono::high_resolution_clock::now();
        measurement.executionTimeMs = loopDelayMs;
        measurement.componentName = "FlightControlComputer";
        measurement.functionName = "sensorToActuatorLoop";
        measurement.iterationCount = 1;
        validator.recordTiming(measurement);
    }
}

void FCCTimingValidation::recordTimingBreakdown(const FCCTimingBreakdown& breakdown) {
    std::lock_guard<std::mutex> lock(breakdownMutex_);
    latestBreakdown_ = breakdown;
    
    // Validate cycle time and loop delay
    validateCycleTime(breakdown.totalCycleTime);
    validateLoopDelay(breakdown.totalLoopDelay);
}

FCCTimingValidation::FCCTimingBreakdown FCCTimingValidation::getLatestBreakdown() {
    std::lock_guard<std::mutex> lock(breakdownMutex_);
    return latestBreakdown_;
}

bool FCCTimingValidation::isCycleTimeCompliant() {
    std::lock_guard<std::mutex> lock(breakdownMutex_);
    return latestBreakdown_.cycleTimeCompliant;
}

bool FCCTimingValidation::isLoopDelayCompliant() {
    std::lock_guard<std::mutex> lock(breakdownMutex_);
    return latestBreakdown_.loopDelayCompliant;
}

// =============================================================================
// AFD Timing Validation Implementation
// =============================================================================

std::mutex AFDTimingValidation::transitionMutex_;
std::vector<AFDTimingValidation::ModeTransitionTiming> AFDTimingValidation::transitionHistory_;
std::vector<AFDTimingValidation::PilotOverrideTiming> AFDTimingValidation::overrideHistory_;
std::atomic<size_t> AFDTimingValidation::transitionViolations_{0};
std::atomic<size_t> AFDTimingValidation::overrideViolations_{0};

void AFDTimingValidation::initialize() {
    auto& validator = TimingValidation::getInstance();
    
    // AFD-TIME-001: Mode transitions shall complete within 1s (Section 2.2)
    TimingValidation::TimingRequirement transitionReq;
    transitionReq.requirementId = "AFD-TIME-001";
    transitionReq.componentName = "AutopilotFlightDirector";
    transitionReq.functionName = "engageMode";
    transitionReq.maxTimeMs = 1000.0;
    transitionReq.warningThresholdMs = 800.0;
    transitionReq.dal = DesignAssuranceLevel::DAL_B;
    transitionReq.description = "Mode transitions shall complete within 1 second";
    transitionReq.enabled = true;
    validator.registerRequirement(transitionReq);
    
    // AFD-TIME-002: Pilot override response within 100ms (Section 2.1)
    TimingValidation::TimingRequirement overrideReq;
    overrideReq.requirementId = "AFD-TIME-002";
    overrideReq.componentName = "AutopilotFlightDirector";
    overrideReq.functionName = "processInputs";
    overrideReq.maxTimeMs = 100.0;
    overrideReq.warningThresholdMs = 80.0;
    overrideReq.dal = DesignAssuranceLevel::DAL_A;
    overrideReq.description = "Pilot override shall be recognized within 100ms";
    overrideReq.enabled = true;
    validator.registerRequirement(overrideReq);
    
    // AFD-TIME-003: Annunciation timing (Section 2.2)
    TimingValidation::TimingRequirement annunciationReq;
    annunciationReq.requirementId = "AFD-TIME-003";
    annunciationReq.componentName = "ModeAnnunciationManager";
    annunciationReq.functionName = "processAnnunciationTiming";
    annunciationReq.maxTimeMs = 500.0;
    annunciationReq.warningThresholdMs = 400.0;
    annunciationReq.dal = DesignAssuranceLevel::DAL_B;
    annunciationReq.description = "Mode annunciations must update within 0.5 seconds";
    annunciationReq.enabled = true;
    validator.registerRequirement(annunciationReq);
    
    Logger::info("AFDTimingValidation initialized with DO-178C requirements");
}

void AFDTimingValidation::validateModeTransition(const ModeTransitionTiming& timing) {
    std::lock_guard<std::mutex> lock(transitionMutex_);
    transitionHistory_.push_back(timing);
    
    if (!timing.transitionCompliant) {
        transitionViolations_++;
        Logger::error("AFD mode transition timing violation: " + 
                 std::to_string(timing.transitionTimeMs) + "ms > 1000ms limit");
    }
    
    if (!timing.annunciationCompliant) {
        Logger::error("AFD annunciation timing violation: " + 
                 std::to_string(timing.annunciationTimeMs) + "ms > 500ms limit");
    }
}

void AFDTimingValidation::validatePilotOverride(const PilotOverrideTiming& timing) {
    std::lock_guard<std::mutex> lock(transitionMutex_);
    overrideHistory_.push_back(timing);
    
    if (!timing.withinRequirement) {
        overrideViolations_++;
        Logger::error("AFD pilot override timing violation: " + 
                 std::to_string(timing.responseTimeMs) + "ms > 100ms limit");
    }
}

// =============================================================================
// Sensor Timing Validation Implementation  
// =============================================================================

std::mutex BasicSensorTimingValidation::sensorMutex_;
std::map<std::string, std::vector<BasicSensorTimingValidation::SensorProcessingTiming>> 
    BasicSensorTimingValidation::sensorTimingHistory_;
std::atomic<size_t> BasicSensorTimingValidation::processingViolations_{0};
std::atomic<size_t> BasicSensorTimingValidation::latencyViolations_{0};
std::atomic<size_t> BasicSensorTimingValidation::faultDetectionViolations_{0};

void BasicSensorTimingValidation::initialize() {
    auto& validator = TimingValidation::getInstance();
    
    // SENS-TIME-001: 40Hz processing requirement (Section 3.2)
    TimingValidation::TimingRequirement processingReq;
    processingReq.requirementId = "SENS-TIME-001";
    processingReq.componentName = "SensorInterface";
    processingReq.functionName = "processSensorData";
    processingReq.maxTimeMs = 25.0; // 40Hz = 25ms period
    processingReq.warningThresholdMs = 20.0;
    processingReq.dal = DesignAssuranceLevel::DAL_A;
    processingReq.description = "Sensor data must be processed at minimum 40Hz";
    processingReq.enabled = true;
    validator.registerRequirement(processingReq);
    
    // SENS-TIME-002: 50ms latency requirement (Section 3.2)
    TimingValidation::TimingRequirement latencyReq;
    latencyReq.requirementId = "SENS-TIME-002";
    latencyReq.componentName = "SensorInterface";
    latencyReq.functionName = "sensorPipeline";
    latencyReq.maxTimeMs = 50.0;
    latencyReq.warningThresholdMs = 40.0;
    latencyReq.dal = DesignAssuranceLevel::DAL_A;
    latencyReq.description = "End-to-end sensor pipeline latency must be < 50ms";
    latencyReq.enabled = true;
    validator.registerRequirement(latencyReq);
    
    // SENS-TIME-003: 200ms fault detection requirement (Section 3.1)
    TimingValidation::TimingRequirement faultReq;
    faultReq.requirementId = "SENS-TIME-003";
    faultReq.componentName = "SensorInterface";
    faultReq.functionName = "faultDetection";
    faultReq.maxTimeMs = 200.0;
    faultReq.warningThresholdMs = 160.0;
    faultReq.dal = DesignAssuranceLevel::DAL_A;
    faultReq.description = "Sensor fault detection within 200ms";
    faultReq.enabled = true;
    validator.registerRequirement(faultReq);
    
    Logger::info("SensorTimingValidation initialized with DO-178C requirements");
}

// Additional methods for sensor timing validation would be implemented here...
// (Similar pattern as FCC and AFD implementations)

// =============================================================================
// Utility Functions for Cleanup
// =============================================================================

void TimingValidation::cleanupOldMeasurements() {
    auto cutoffTime = std::chrono::high_resolution_clock::now() - std::chrono::hours(1);
    
    for (auto& [key, measurementList] : measurements_) {
        measurementList.erase(
            std::remove_if(measurementList.begin(), measurementList.end(),
                [cutoffTime](const TimingMeasurement& m) {
                    return m.endTime < cutoffTime;
                }),
            measurementList.end());
    }
}

void TimingValidation::initializeFCCRequirements(TimingValidation& validator) {
    FCCTimingValidation::initialize();
}

void TimingValidation::initializeAFDRequirements(TimingValidation& validator) {
    AFDTimingValidation::initialize();
}

void TimingValidation::initializeSensorRequirements(TimingValidation& validator) {
    BasicSensorTimingValidation::initialize();
}

} // namespace ap