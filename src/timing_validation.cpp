#include "timing_validation.h"
#include "logger.h"
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <fstream>
#include <cmath>
#include <cstring>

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

void TimingValidation::reset() {
    std::lock_guard<std::mutex> lock(dataMutex_);
    requirements_.clear();
    measurements_.clear();
    componentStats_.clear();
    violations_.clear();
    violationCallback_ = {};
    realTimeMonitoringEnabled_ = false;
    monitoringPeriod_ = std::chrono::milliseconds(100);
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
        TimingMeasurement measurement{};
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

    TimingMeasurement mutableMeasurement = measurement;
    mutableMeasurement.withinRequirement = true;
    checkRequirement(mutableMeasurement);

    std::string key = mutableMeasurement.componentName + "::" + mutableMeasurement.functionName;
    measurements_[key].push_back(mutableMeasurement);
    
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
    measurement.withinRequirement = true;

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
                violation.warning_only = req.warning_only;
                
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
    
    const std::string severity =
        violation.critical && !violation.warning_only ? "CRITICAL" : "WARNING";
    const std::string message =
        "TIMING VIOLATION [" + severity + "] " + violation.requirementId +
        ": " + violation.componentName + "::" + violation.functionName +
        " took " + std::to_string(violation.measuredTimeMs) + "ms (limit: " +
        std::to_string(violation.requiredTimeMs) + "ms, excess: " +
        std::to_string(violation.excessTimeMs) + "ms)";
    if (violation.critical && !violation.warning_only) {
        Logger::error(message);
    } else {
        Logger::warning(message);
    }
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
std::atomic<bool> FCCTimingValidation::cycleTimeEventLatched_{false};
std::atomic<bool> FCCTimingValidation::loopDelayEventLatched_{false};
std::atomic_flag FCCTimingValidation::breakdownWriter_ = ATOMIC_FLAG_INIT;
std::atomic<uint64_t> FCCTimingValidation::breakdownSequence_{0};
std::atomic<uint64_t> FCCTimingValidation::breakdownValues_[9]{};
std::atomic<TimePoint::duration::rep> FCCTimingValidation::sensorInputTicks_{0};
std::atomic<uint64_t> FCCTimingValidation::droppedBreakdownCount_{0};
FCCSafetyEventRecorder FCCTimingValidation::monitoringEvents_{};

namespace {

uint64_t encodeTimingValue(double value) noexcept {
    uint64_t encoded = 0;
    static_assert(sizeof(encoded) == sizeof(value), "Timing values require binary64 storage");
    std::memcpy(&encoded, &value, sizeof(encoded));
    return encoded;
}

double decodeTimingValue(uint64_t encoded) noexcept {
    double value = 0.0;
    std::memcpy(&value, &encoded, sizeof(value));
    return value;
}

}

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
    cycleTimeReq.warning_only = true;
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
    loopDelayReq.warning_only = true;
    validator.registerRequirement(loopDelayReq);
    
    Logger::info("FCCTimingValidation initialized with DO-178C requirements");
}

void FCCTimingValidation::validateCycleTime(double cycleTimeMs) {
    if (!std::isfinite(cycleTimeMs) || cycleTimeMs < 0.0 || cycleTimeMs > 20.0) {
        cycleTimeViolations_.fetch_add(1, std::memory_order_relaxed);
        if (continuousMonitoringEnabled_.load(std::memory_order_relaxed) &&
            !cycleTimeEventLatched_.exchange(true, std::memory_order_relaxed)) {
            monitoringEvents_.tryRecord({
                FCCSafetyEventCode::CYCLE_TIME_VIOLATION, 0, cycleTimeMs, 20.0});
        }
    } else {
        cycleTimeEventLatched_.store(false, std::memory_order_relaxed);
    }
}

void FCCTimingValidation::validateLoopDelay(double loopDelayMs) {
    if (!std::isfinite(loopDelayMs) || loopDelayMs < 0.0 || loopDelayMs > 40.0) {
        loopDelayViolations_.fetch_add(1, std::memory_order_relaxed);
        if (continuousMonitoringEnabled_.load(std::memory_order_relaxed) &&
            !loopDelayEventLatched_.exchange(true, std::memory_order_relaxed)) {
            monitoringEvents_.tryRecord({
                FCCSafetyEventCode::LOOP_DELAY_VIOLATION, 0, loopDelayMs, 40.0});
        }
    } else {
        loopDelayEventLatched_.store(false, std::memory_order_relaxed);
    }
}

void FCCTimingValidation::recordTimingBreakdown(const FCCTimingBreakdown& breakdown) {
    if (!breakdownWriter_.test_and_set(std::memory_order_acquire)) {
        breakdownSequence_.fetch_add(1, std::memory_order_acq_rel);
        // Publish the sample time and its measurements under the same sequence.
        std::atomic_thread_fence(std::memory_order_release);
        breakdownValues_[0].store(encodeTimingValue(breakdown.sensorReadTime), std::memory_order_relaxed);
        breakdownValues_[1].store(encodeTimingValue(breakdown.dataValidationTime), std::memory_order_relaxed);
        breakdownValues_[2].store(encodeTimingValue(breakdown.controlLawComputationTime), std::memory_order_relaxed);
        breakdownValues_[3].store(encodeTimingValue(breakdown.actuatorCommandTime), std::memory_order_relaxed);
        breakdownValues_[4].store(encodeTimingValue(breakdown.healthMonitoringTime), std::memory_order_relaxed);
        breakdownValues_[5].store(encodeTimingValue(breakdown.crossChannelCheckTime), std::memory_order_relaxed);
        breakdownValues_[6].store(encodeTimingValue(breakdown.totalCycleTime), std::memory_order_relaxed);
        breakdownValues_[7].store(encodeTimingValue(
            breakdown.loopDelayMeasured ? breakdown.totalLoopDelay : 0.0), std::memory_order_relaxed);
        const uint64_t compliance_flags =
            (breakdown.cycleTimeCompliant ? 1ULL : 0ULL) |
            (breakdown.loopDelayMeasured && breakdown.loopDelayCompliant ? 2ULL : 0ULL) |
            (breakdown.loopDelayMeasured ? 4ULL : 0ULL);
        breakdownValues_[8].store(compliance_flags, std::memory_order_relaxed);
        sensorInputTicks_.store(breakdown.loopDelayMeasured
            ? breakdown.sensorInputTime.time_since_epoch().count() : 0, std::memory_order_relaxed);
        breakdownSequence_.fetch_add(1, std::memory_order_release);
        breakdownWriter_.clear(std::memory_order_release);
    } else {
        droppedBreakdownCount_.fetch_add(1, std::memory_order_relaxed);
    }

    validateCycleTime(breakdown.totalCycleTime);
    if (breakdown.loopDelayMeasured) {
        validateLoopDelay(breakdown.totalLoopDelay);
    }

}

FCCTimingValidation::FCCTimingBreakdown FCCTimingValidation::getLatestBreakdown() {
    FCCTimingBreakdown breakdown{};
    for (;;) {
        const uint64_t sequence_before = breakdownSequence_.load(std::memory_order_acquire);
        if ((sequence_before & 1U) != 0U) {
            continue;
        }

        uint64_t values[9]{};
        for (size_t index = 0; index < 9; ++index) {
            values[index] = breakdownValues_[index].load(std::memory_order_relaxed);
        }
        const auto input_ticks = sensorInputTicks_.load(std::memory_order_relaxed);

        std::atomic_thread_fence(std::memory_order_acquire);
        const uint64_t sequence_after = breakdownSequence_.load(std::memory_order_acquire);
        if (sequence_before != sequence_after) {
            continue;
        }

        breakdown.sensorReadTime = decodeTimingValue(values[0]);
        breakdown.dataValidationTime = decodeTimingValue(values[1]);
        breakdown.controlLawComputationTime = decodeTimingValue(values[2]);
        breakdown.actuatorCommandTime = decodeTimingValue(values[3]);
        breakdown.healthMonitoringTime = decodeTimingValue(values[4]);
        breakdown.crossChannelCheckTime = decodeTimingValue(values[5]);
        breakdown.totalCycleTime = decodeTimingValue(values[6]);
        breakdown.totalLoopDelay = decodeTimingValue(values[7]);
        breakdown.cycleTimeCompliant = (values[8] & 1ULL) != 0ULL;
        breakdown.loopDelayCompliant = (values[8] & 2ULL) != 0ULL;
        breakdown.loopDelayMeasured = (values[8] & 4ULL) != 0ULL;
        breakdown.sensorInputTime = TimePoint{TimePoint::duration{input_ticks}};
        return breakdown;
    }
}

bool FCCTimingValidation::tryReadMonitoringEvent(FCCSafetyEvent& event) noexcept {
    return monitoringEvents_.tryRead(event);
}

uint64_t FCCTimingValidation::getDroppedMonitoringEventCount() noexcept {
    return monitoringEvents_.droppedEventCount();
}

uint64_t FCCTimingValidation::getDroppedBreakdownCount() noexcept {
    return droppedBreakdownCount_.load(std::memory_order_relaxed);
}

bool FCCTimingValidation::isCycleTimeCompliant() {
    return getLatestBreakdown().cycleTimeCompliant;
}

bool FCCTimingValidation::isLoopDelayCompliant() {
    return getLatestBreakdown().loopDelayCompliant;
}

void FCCTimingValidation::enableContinuousMonitoring(bool enable) {
    continuousMonitoringEnabled_ = enable;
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
    processingReq.functionName = "update";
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

void TimingValidation::initializeFEPRequirements(TimingValidation& validator) {
    FEPTimingValidation::initialize();
}

void TimingValidation::initializeStallProtectionRequirements(TimingValidation& validator) {
    StallProtectionTimingValidation::initialize();
}

void TimingValidation::enableRequirement(const std::string& requirementId, bool enable) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    auto it = requirements_.find(requirementId);
    if (it != requirements_.end()) {
        it->second.enabled = enable;
    }
}

void TimingValidation::setViolationCallback(std::function<void(const TimingViolation&)> callback) {
    violationCallback_ = callback;
}

std::vector<TimingValidation::TimingViolation> TimingValidation::getViolations(const std::string& componentName) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    if (componentName.empty()) {
        return violations_;
    }
    std::vector<TimingViolation> filtered;
    for (const auto& v : violations_) {
        if (v.componentName == componentName) {
            filtered.push_back(v);
        }
    }
    return filtered;
}

bool TimingValidation::isSystemCompliant() const {
    return getSystemHealth().systemHealthy;
}

void TimingValidation::generateTimingReport(const std::string& filename) const {
    generateComplianceReport(filename);
}

void TimingValidation::exportViolationLog(const std::string& filename) const {
    std::ofstream log(filename);
    if (!log.is_open()) {
        Logger::error("Failed to open violation log file: " + filename);
        return;
    }

    std::lock_guard<std::mutex> lock(dataMutex_);
    for (const auto& v : violations_) {
        log << v.timestamp.time_since_epoch().count() << ","
            << v.requirementId << ","
            << v.componentName << ","
            << v.functionName << ","
            << v.measuredTimeMs << ","
            << v.requiredTimeMs << ","
            << v.excessTimeMs << ","
            << (v.critical ? "CRITICAL" : "WARNING") << "\n";
    }
    log.close();
}

void TimingValidation::enableRealTimeMonitoring(bool enable) {
    realTimeMonitoringEnabled_ = enable;
}

void TimingValidation::setMonitoringPeriod(std::chrono::milliseconds period) {
    monitoringPeriod_ = period;
}

size_t FCCTimingValidation::getViolationCount() {
    return cycleTimeViolations_ + loopDelayViolations_;
}

void FCCTimingValidation::resetViolationCount() {
    cycleTimeViolations_ = 0;
    loopDelayViolations_ = 0;
    cycleTimeEventLatched_.store(false, std::memory_order_relaxed);
    loopDelayEventLatched_.store(false, std::memory_order_relaxed);
}

std::vector<AFDTimingValidation::ModeTransitionTiming> AFDTimingValidation::getTransitionHistory() {
    std::lock_guard<std::mutex> lock(transitionMutex_);
    return transitionHistory_;
}

std::vector<AFDTimingValidation::PilotOverrideTiming> AFDTimingValidation::getOverrideHistory() {
    std::lock_guard<std::mutex> lock(transitionMutex_);
    return overrideHistory_;
}

bool AFDTimingValidation::isTransitionTimingCompliant() {
    return transitionViolations_ == 0;
}

bool AFDTimingValidation::isOverrideTimingCompliant() {
    return overrideViolations_ == 0;
}

void AFDTimingValidation::validateAnnunciation(double annunciationTimeMs) {
    if (annunciationTimeMs > 500.0) {
        Logger::error("AFD annunciation timing violation: " +
                 std::to_string(annunciationTimeMs) + "ms > 500ms limit");
    }
}

static std::map<std::string, bool> s_processingCompliant;
static std::map<std::string, bool> s_latencyCompliant;
static std::map<std::string, bool> s_faultDetectionCompliant;

void BasicSensorTimingValidation::validateProcessingTime(const std::string& sensorType, double processingTimeMs) {
    std::lock_guard<std::mutex> lock(sensorMutex_);
    if (processingTimeMs > 25.0) {
        processingViolations_++;
        s_processingCompliant[sensorType] = false;
        Logger::error("Sensor processing time violation for " + sensorType + ": " +
                 std::to_string(processingTimeMs) + "ms > 25ms limit");
    } else {
        if (s_processingCompliant.find(sensorType) == s_processingCompliant.end()) {
            s_processingCompliant[sensorType] = true;
        }
    }
}

void BasicSensorTimingValidation::validateLatency(const std::string& sensorType, double latencyMs) {
    std::lock_guard<std::mutex> lock(sensorMutex_);
    if (latencyMs > 50.0) {
        latencyViolations_++;
        s_latencyCompliant[sensorType] = false;
        Logger::error("Sensor latency violation for " + sensorType + ": " +
                 std::to_string(latencyMs) + "ms > 50ms limit");
    } else {
        if (s_latencyCompliant.find(sensorType) == s_latencyCompliant.end()) {
            s_latencyCompliant[sensorType] = true;
        }
    }
}

void BasicSensorTimingValidation::validateFaultDetection(const std::string& sensorType, double faultDetectionTimeMs) {
    std::lock_guard<std::mutex> lock(sensorMutex_);
    if (faultDetectionTimeMs > 200.0) {
        faultDetectionViolations_++;
        s_faultDetectionCompliant[sensorType] = false;
        Logger::error("Sensor fault detection time violation for " + sensorType + ": " +
                 std::to_string(faultDetectionTimeMs) + "ms > 200ms limit");
    } else {
        if (s_faultDetectionCompliant.find(sensorType) == s_faultDetectionCompliant.end()) {
            s_faultDetectionCompliant[sensorType] = true;
        }
    }
}

void BasicSensorTimingValidation::recordSensorTiming(const SensorProcessingTiming& timing) {
    std::lock_guard<std::mutex> lock(sensorMutex_);
    sensorTimingHistory_[timing.sensorType].push_back(timing);
}

std::vector<BasicSensorTimingValidation::SensorProcessingTiming> BasicSensorTimingValidation::getSensorTimingHistory(const std::string& sensorType) {
    std::lock_guard<std::mutex> lock(sensorMutex_);
    if (sensorType.empty()) {
        std::vector<SensorProcessingTiming> all;
        for (const auto& [type, history] : sensorTimingHistory_) {
            all.insert(all.end(), history.begin(), history.end());
        }
        return all;
    }
    auto it = sensorTimingHistory_.find(sensorType);
    if (it != sensorTimingHistory_.end()) {
        return it->second;
    }
    return {};
}

bool BasicSensorTimingValidation::isProcessingCompliant(const std::string& sensorType) {
    auto it = s_processingCompliant.find(sensorType);
    if (it != s_processingCompliant.end()) {
        return it->second;
    }
    return true;
}

bool BasicSensorTimingValidation::isLatencyCompliant(const std::string& sensorType) {
    auto it = s_latencyCompliant.find(sensorType);
    if (it != s_latencyCompliant.end()) {
        return it->second;
    }
    return true;
}

bool BasicSensorTimingValidation::isFaultDetectionCompliant(const std::string& sensorType) {
    auto it = s_faultDetectionCompliant.find(sensorType);
    if (it != s_faultDetectionCompliant.end()) {
        return it->second;
    }
    return true;
}

std::mutex FEPTimingValidation::fepMutex_;
std::vector<FEPTimingValidation::FEPInterventionTiming> FEPTimingValidation::interventionHistory_;
std::atomic<size_t> FEPTimingValidation::interventionViolations_{0};

void FEPTimingValidation::initialize() {
    auto& validator = TimingValidation::getInstance();

    TimingValidation::TimingRequirement interventionReq;
    interventionReq.requirementId = "FEP-TIME-001";
    interventionReq.componentName = "FlightEnvelopeProtection";
    interventionReq.functionName = "protectCommands";
    interventionReq.maxTimeMs = 200.0;
    interventionReq.warningThresholdMs = 160.0;
    interventionReq.dal = DesignAssuranceLevel::DAL_A;
    interventionReq.description = "FEP intervention from detection to override within 200ms";
    interventionReq.enabled = true;
    validator.registerRequirement(interventionReq);

    TimingValidation::TimingRequirement monitoringReq;
    monitoringReq.requirementId = "FEP-TIME-002";
    monitoringReq.componentName = "FlightEnvelopeProtection";
    monitoringReq.functionName = "update";
    monitoringReq.maxTimeMs = 50.0;
    monitoringReq.warningThresholdMs = 40.0;
    monitoringReq.dal = DesignAssuranceLevel::DAL_A;
    monitoringReq.description = "Continuous envelope monitoring within 50ms";
    monitoringReq.enabled = true;
    validator.registerRequirement(monitoringReq);

    interventionViolations_ = 0;
    Logger::info("FEPTimingValidation initialized with DO-178C requirements");
}

void FEPTimingValidation::validateIntervention(const FEPInterventionTiming& timing) {
    std::lock_guard<std::mutex> lock(fepMutex_);
    interventionHistory_.push_back(timing);

    if (timing.totalResponseTimeMs > 200.0) {
        interventionViolations_++;
        Logger::error("FEP intervention timing violation: " +
                 std::to_string(timing.totalResponseTimeMs) + "ms > 200ms limit");
    }
}

void FEPTimingValidation::recordDetectionTime(const std::string& parameter, double detectionTimeMs) {
    Logger::info("FEP detection time for " + parameter + ": " + std::to_string(detectionTimeMs) + "ms");
}

void FEPTimingValidation::recordInterventionTime(const std::string& parameter, double interventionTimeMs) {
    Logger::info("FEP intervention time for " + parameter + ": " + std::to_string(interventionTimeMs) + "ms");
}

std::vector<FEPTimingValidation::FEPInterventionTiming> FEPTimingValidation::getInterventionHistory() {
    std::lock_guard<std::mutex> lock(fepMutex_);
    return interventionHistory_;
}

bool FEPTimingValidation::isInterventionTimingCompliant() {
    return interventionViolations_ == 0;
}

double FEPTimingValidation::getAverageInterventionTime() {
    std::lock_guard<std::mutex> lock(fepMutex_);
    if (interventionHistory_.empty()) {
        return 0.0;
    }
    double sum = 0.0;
    for (const auto& t : interventionHistory_) {
        sum += t.totalResponseTimeMs;
    }
    return sum / interventionHistory_.size();
}

std::mutex StallProtectionTimingValidation::stallMutex_;
std::vector<StallProtectionTimingValidation::StallProtectionTiming> StallProtectionTimingValidation::timingHistory_;
std::atomic<size_t> StallProtectionTimingValidation::warningViolations_{0};
std::atomic<size_t> StallProtectionTimingValidation::pusherViolations_{0};

void StallProtectionTimingValidation::initialize() {
    auto& validator = TimingValidation::getInstance();

    TimingValidation::TimingRequirement warningReq;
    warningReq.requirementId = "SPS-TIME-001";
    warningReq.componentName = "StallProtectionSystem";
    warningReq.functionName = "updateStickShaker";
    warningReq.maxTimeMs = 100.0;
    warningReq.warningThresholdMs = 80.0;
    warningReq.dal = DesignAssuranceLevel::DAL_A;
    warningReq.description = "Stall warning activation within 100ms";
    warningReq.enabled = true;
    validator.registerRequirement(warningReq);

    TimingValidation::TimingRequirement pusherReq;
    pusherReq.requirementId = "SPS-TIME-002";
    pusherReq.componentName = "StallProtectionSystem";
    pusherReq.functionName = "updateStickPusher";
    pusherReq.maxTimeMs = 1000.0;
    pusherReq.warningThresholdMs = 800.0;
    pusherReq.dal = DesignAssuranceLevel::DAL_A;
    pusherReq.description = "Stick pusher activation within 1 second of sustained critical AoA";
    pusherReq.enabled = true;
    validator.registerRequirement(pusherReq);

    TimingValidation::TimingRequirement detectionReq;
    detectionReq.requirementId = "SPS-TIME-003";
    detectionReq.componentName = "StallProtectionSystem";
    detectionReq.functionName = "update";
    detectionReq.maxTimeMs = 50.0;
    detectionReq.warningThresholdMs = 40.0;
    detectionReq.dal = DesignAssuranceLevel::DAL_A;
    detectionReq.description = "Stall detection and state update within 50ms";
    detectionReq.enabled = true;
    validator.registerRequirement(detectionReq);

    warningViolations_ = 0;
    pusherViolations_ = 0;
    Logger::info("StallProtectionTimingValidation initialized with DO-178C requirements");
}

void StallProtectionTimingValidation::validateWarningTime(double warningTimeMs) {
    if (warningTimeMs > 100.0) {
        warningViolations_++;
        Logger::error("Stall warning timing violation: " +
                 std::to_string(warningTimeMs) + "ms > 100ms limit");
    }
}

void StallProtectionTimingValidation::validatePusherActivation(double pusherActivationTimeMs) {
    if (pusherActivationTimeMs > 1000.0) {
        pusherViolations_++;
        Logger::error("Stick pusher timing violation: " +
                 std::to_string(pusherActivationTimeMs) + "ms > 1000ms limit");
    }
}

void StallProtectionTimingValidation::recordStallProtectionTiming(const StallProtectionTiming& timing) {
    std::lock_guard<std::mutex> lock(stallMutex_);
    timingHistory_.push_back(timing);
}

std::vector<StallProtectionTimingValidation::StallProtectionTiming> StallProtectionTimingValidation::getTimingHistory() {
    std::lock_guard<std::mutex> lock(stallMutex_);
    return timingHistory_;
}

bool StallProtectionTimingValidation::isWarningTimingCompliant() {
    return warningViolations_ == 0;
}

bool StallProtectionTimingValidation::isPusherTimingCompliant() {
    return pusherViolations_ == 0;
}

} // namespace ap
