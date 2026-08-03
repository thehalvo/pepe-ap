#include "real_time_fault_constraint_validation.h"
#include "logger.h"
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <fstream>
#include <cmath>
#include <sstream>

namespace ap {

// =============================================================================
// RealTimeFaultConstraintValidation Implementation
// =============================================================================

RealTimeFaultConstraintValidation::RealTimeFaultConstraintValidation()
    : faultInjectionModeEnabled_(false)
    , timingValidator_(TimingValidation::getInstance())
    , metricsManager_(PerformanceMetricsManager::getInstance()) {
    
    faultInjectionController_ = std::make_unique<FaultInjectionController>();
}

RealTimeFaultConstraintValidation& RealTimeFaultConstraintValidation::getInstance() {
    static RealTimeFaultConstraintValidation instance;
    return instance;
}

void RealTimeFaultConstraintValidation::reset() {
    faultInjectionController_->deactivateAllScenarios();

    std::lock_guard<std::mutex> lock(dataMutex_);
    faultRequirements_.clear();
    faultMeasurements_.clear();
    faultViolations_.clear();
    currentSystemFaults_.clear();
    faultViolationCallback_ = nullptr;
}

void RealTimeFaultConstraintValidation::registerFaultRequirement(const FaultTimingRequirement& requirement) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    faultRequirements_[requirement.requirementId] = requirement;
    
    Logger::info("Registered fault timing requirement: " + requirement.requirementId + 
             " for " + requirement.componentName + "::" + requirement.functionName +
             " under " + faultConditionToString(requirement.faultCondition) +
             " (max: " + std::to_string(requirement.maxTimeMs) + "ms, " +
             "normal: " + std::to_string(requirement.normalMaxTimeMs) + "ms)");
}

std::string RealTimeFaultConstraintValidation::faultConditionToString(FaultCondition fault) const {
    switch (fault) {
        case FaultCondition::NONE: return "NONE";
        case FaultCondition::SENSOR_FAILURE: return "SENSOR_FAILURE";
        case FaultCondition::SENSOR_DEGRADED: return "SENSOR_DEGRADED";
        case FaultCondition::CHANNEL_FAILURE: return "CHANNEL_FAILURE";
        case FaultCondition::PROCESSING_OVERLOAD: return "PROCESSING_OVERLOAD";
        case FaultCondition::MEMORY_CONSTRAINT: return "MEMORY_CONSTRAINT";
        case FaultCondition::COMMUNICATION_FAILURE: return "COMMUNICATION_FAILURE";
        case FaultCondition::ENVIRONMENTAL_STRESS: return "ENVIRONMENTAL_STRESS";
        case FaultCondition::RECOVERY_OPERATION: return "RECOVERY_OPERATION";
        case FaultCondition::MULTIPLE_FAULTS: return "MULTIPLE_FAULTS";
        default: return "UNKNOWN";
    }
}

double RealTimeFaultConstraintValidation::calculateExpectedDegradation(FaultCondition fault) const {
    // Return expected timing degradation factors based on fault type
    switch (fault) {
        case FaultCondition::NONE: return 1.0;
        case FaultCondition::SENSOR_FAILURE: return 1.2;      // 20% degradation
        case FaultCondition::SENSOR_DEGRADED: return 1.1;     // 10% degradation
        case FaultCondition::CHANNEL_FAILURE: return 1.3;     // 30% degradation
        case FaultCondition::PROCESSING_OVERLOAD: return 1.5;  // 50% degradation
        case FaultCondition::MEMORY_CONSTRAINT: return 1.4;    // 40% degradation
        case FaultCondition::COMMUNICATION_FAILURE: return 1.2; // 20% degradation
        case FaultCondition::ENVIRONMENTAL_STRESS: return 1.1;  // 10% degradation
        case FaultCondition::RECOVERY_OPERATION: return 2.0;    // 100% degradation
        case FaultCondition::MULTIPLE_FAULTS: return 2.5;       // 150% degradation
        default: return 1.0;
    }
}

bool RealTimeFaultConstraintValidation::isCriticalFaultCombination(
    const std::vector<FaultCondition>& faults) const {
    
    // Check for critical fault combinations
    bool hasChannelFailure = std::find(faults.begin(), faults.end(), 
                                      FaultCondition::CHANNEL_FAILURE) != faults.end();
    bool hasSensorFailure = std::find(faults.begin(), faults.end(), 
                                     FaultCondition::SENSOR_FAILURE) != faults.end();
    bool hasProcessingOverload = std::find(faults.begin(), faults.end(), 
                                          FaultCondition::PROCESSING_OVERLOAD) != faults.end();
    
    // Critical if multiple major failures occur simultaneously
    return (hasChannelFailure && hasSensorFailure) || 
           (hasChannelFailure && hasProcessingOverload) ||
           (faults.size() >= 3);
}

// =============================================================================
// FaultTimingValidator Implementation
// =============================================================================

RealTimeFaultConstraintValidation::FaultTimingValidator::FaultTimingValidator(
    const std::string& componentName,
    const std::string& functionName,
    RealTimeFaultConstraintValidation* validator)
    : componentName_(componentName)
    , functionName_(functionName)
    , validator_(validator)
    , startTime_(std::chrono::high_resolution_clock::now())
    , activeFaultCondition_(FaultCondition::NONE)
    , detectionTimeMs_(0.0)
    , recoveryTimeMs_(0.0) {
}

RealTimeFaultConstraintValidation::FaultTimingValidator::~FaultTimingValidator() {
    auto endTime = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        endTime - startTime_).count() / 1000.0;
    
    if (validator_) {
        FaultTimingMeasurement measurement{};
        measurement.startTime = startTime_;
        measurement.endTime = endTime;
        measurement.executionTimeMs = duration;
        measurement.componentName = componentName_;
        measurement.functionName = functionName_;
        measurement.activeFaultCondition = activeFaultCondition_;
        measurement.simultaneousFaults = simultaneousFaults_;
        measurement.iterationCount = 1;
        measurement.detectionTimeMs = detectionTimeMs_;
        measurement.recoveryTimeMs = recoveryTimeMs_;
        measurement.faultDetected = detectionTimeMs_ > 0.0;
        measurement.recoverySuccessful = recoveryTimeMs_ > 0.0 && recoveryTimeMs_ < 10000.0; // 10s max
        
        validator_->recordFaultTiming(measurement);
    }
}

void RealTimeFaultConstraintValidation::FaultTimingValidator::setActiveFaultCondition(FaultCondition fault) {
    activeFaultCondition_ = fault;
}

void RealTimeFaultConstraintValidation::FaultTimingValidator::addSimultaneousFault(FaultCondition fault) {
    simultaneousFaults_.push_back(fault);
}

void RealTimeFaultConstraintValidation::FaultTimingValidator::recordFaultDetectionTime(double detectionTimeMs) {
    detectionTimeMs_ = detectionTimeMs;
}

void RealTimeFaultConstraintValidation::FaultTimingValidator::recordRecoveryTime(double recoveryTimeMs) {
    recoveryTimeMs_ = recoveryTimeMs;
}

void RealTimeFaultConstraintValidation::FaultTimingValidator::recordPhase(const std::string& phaseName) {
    auto now = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        now - startTime_).count() / 1000.0;
    phaseTimings_[phaseName] = duration;
}

bool RealTimeFaultConstraintValidation::FaultTimingValidator::isWithinRequirement() const {
    auto endTime = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        endTime - startTime_).count() / 1000.0;
    
    return validator_->validateFaultTiming(componentName_, functionName_, duration, activeFaultCondition_);
}

bool RealTimeFaultConstraintValidation::FaultTimingValidator::isWithinDegradedRequirement() const {
    auto endTime = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        endTime - startTime_).count() / 1000.0;
    
    // Check against degraded timing requirements
    std::lock_guard<std::mutex> lock(validator_->dataMutex_);
    
    std::string key = componentName_ + "::" + functionName_;
    for (const auto& [reqId, req] : validator_->faultRequirements_) {
        if (req.componentName == componentName_ && 
            req.functionName == functionName_ && 
            req.faultCondition == activeFaultCondition_ && req.enabled) {
            
            double degradedLimit = req.normalMaxTimeMs * req.degradationFactor;
            return duration <= degradedLimit;
        }
    }
    
    return true; // No specific requirement found
}

void RealTimeFaultConstraintValidation::recordFaultTiming(const FaultTimingMeasurement& measurement) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    
    std::string key = measurement.componentName + "::" + measurement.functionName;
    FaultTimingMeasurement mutableMeasurement = measurement;
    mutableMeasurement.withinRequirement = true;
    mutableMeasurement.withinDegradedRequirement = true;
    checkFaultRequirement(mutableMeasurement);

    faultMeasurements_[key].push_back(mutableMeasurement);
    
    // Update statistics
    updateFaultStatistics(mutableMeasurement);
    
    // Cleanup old measurements periodically
    static size_t callCount = 0;
    if (++callCount % 1000 == 0) {
        cleanupOldFaultMeasurements();
    }
}

bool RealTimeFaultConstraintValidation::validateFaultTiming(
    const std::string& componentName,
    const std::string& functionName,
    double executionTimeMs,
    FaultCondition faultCondition) {
    
    std::lock_guard<std::mutex> lock(dataMutex_);
    
    // Find matching fault requirement
    for (const auto& [reqId, req] : faultRequirements_) {
        if (req.componentName == componentName && 
            req.functionName == functionName && 
            req.faultCondition == faultCondition && req.enabled) {
            
            return executionTimeMs <= req.maxTimeMs;
        }
    }
    
    // Fallback to normal timing validation
    return timingValidator_.validateTiming(componentName, functionName, executionTimeMs);
}

void RealTimeFaultConstraintValidation::checkFaultRequirement(FaultTimingMeasurement& measurement) {
    measurement.withinRequirement = true;
    measurement.withinDegradedRequirement = true;
    measurement.violationReason.clear();

    // Find matching fault requirement
    for (const auto& [reqId, req] : faultRequirements_) {
        if (req.componentName == measurement.componentName && 
            req.functionName == measurement.functionName && 
            req.faultCondition == measurement.activeFaultCondition && req.enabled) {
            
            measurement.withinRequirement = measurement.executionTimeMs <= req.maxTimeMs;
            measurement.withinDegradedRequirement = measurement.executionTimeMs <= 
                (req.normalMaxTimeMs * req.degradationFactor);
            
            if (!measurement.withinRequirement) {
                // Record fault timing violation
                FaultTimingViolation violation;
                violation.timestamp = std::chrono::system_clock::now();
                violation.requirementId = reqId;
                violation.componentName = measurement.componentName;
                violation.functionName = measurement.functionName;
                violation.faultCondition = measurement.activeFaultCondition;
                violation.measuredTimeMs = measurement.executionTimeMs;
                violation.requiredTimeMs = req.maxTimeMs;
                violation.normalRequiredTimeMs = req.normalMaxTimeMs;
                violation.excessTimeMs = measurement.executionTimeMs - req.maxTimeMs;
                violation.degradationFactor = req.degradationFactor;
                violation.dal = req.dal;
                violation.description = req.description;
                violation.critical = (req.dal == DesignAssuranceLevel::DAL_A);
                violation.cascadingFailure = isCriticalFaultCombination(measurement.simultaneousFaults);
                
                measurement.violationReason = "Fault timing violation: " + 
                    std::to_string(measurement.executionTimeMs) + "ms exceeds fault requirement " +
                    std::to_string(req.maxTimeMs) + "ms under " + 
                    faultConditionToString(measurement.activeFaultCondition);
                
                reportFaultViolation(violation);
            }
            break;
        }
    }
}

void RealTimeFaultConstraintValidation::updateFaultStatistics(const FaultTimingMeasurement& measurement) {
    // Update integrated performance metrics
    metricsManager_.getMonitor().recordMetric(
        MetricType::EXECUTION_TIME,
        measurement.executionTimeMs,
        MetricUnit::MILLISECONDS,
        measurement.componentName,
        measurement.functionName + "_" + faultConditionToString(measurement.activeFaultCondition)
    );
    
    // Record fault detection metrics
    if (measurement.faultDetected) {
        metricsManager_.getMonitor().recordMetric(
            MetricType::LATENCY,
            measurement.detectionTimeMs,
            MetricUnit::MILLISECONDS,
            measurement.componentName,
            "faultDetection"
        );
    }
    
    // Record recovery metrics
    if (measurement.recoverySuccessful) {
        metricsManager_.getMonitor().recordMetric(
            MetricType::LATENCY,
            measurement.recoveryTimeMs,
            MetricUnit::MILLISECONDS,
            measurement.componentName,
            "faultRecovery"
        );
    }
}

void RealTimeFaultConstraintValidation::reportFaultViolation(const FaultTimingViolation& violation) {
    faultViolations_.push_back(violation);
    
    // Call violation callback if set
    if (faultViolationCallback_) {
        faultViolationCallback_(violation);
    }
    
    // Log the violation
    std::string severity = violation.critical ? "CRITICAL" : "WARNING";
    std::string cascading = violation.cascadingFailure ? " [CASCADING]" : "";
    
    Logger::error("FAULT TIMING VIOLATION [" + severity + "]" + cascading + " " + 
              violation.requirementId + ": " + violation.componentName + "::" + 
              violation.functionName + " took " + std::to_string(violation.measuredTimeMs) + 
              "ms (limit: " + std::to_string(violation.requiredTimeMs) + 
              "ms, normal: " + std::to_string(violation.normalRequiredTimeMs) + 
              "ms) under " + faultConditionToString(violation.faultCondition));
}

RealTimeFaultConstraintValidation::FaultTimingHealth 
RealTimeFaultConstraintValidation::getFaultTimingHealth() const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    
    FaultTimingHealth health;
    health.lastUpdateTime = std::chrono::system_clock::now();
    health.totalViolations = faultViolations_.size();
    
    // Count critical violations
    health.criticalViolations = std::count_if(faultViolations_.begin(), faultViolations_.end(),
        [](const FaultTimingViolation& v) { return v.critical; });
    
    // Count fault condition violations
    health.faultConditionViolations = std::count_if(faultViolations_.begin(), faultViolations_.end(),
        [](const FaultTimingViolation& v) { return v.faultCondition != FaultCondition::NONE; });
    
    // Violations by fault type
    for (const auto& violation : faultViolations_) {
        health.violationsByFaultType[violation.faultCondition]++;
        health.violationsByComponent[violation.componentName]++;
    }
    
    // Calculate compliance rates
    size_t totalMeasurements = 0;
    size_t totalFaultMeasurements = 0;
    
    for (const auto& [key, measurements] : faultMeasurements_) {
        totalMeasurements += measurements.size();
        totalFaultMeasurements += std::count_if(measurements.begin(), measurements.end(),
            [](const FaultTimingMeasurement& m) { return m.activeFaultCondition != FaultCondition::NONE; });
    }
    
    if (totalMeasurements > 0) {
        health.overallComplianceRate = 1.0 - (static_cast<double>(health.totalViolations) / totalMeasurements);
    } else {
        health.overallComplianceRate = 1.0;
    }
    
    if (totalFaultMeasurements > 0) {
        health.faultConditionComplianceRate = 1.0 - 
            (static_cast<double>(health.faultConditionViolations) / totalFaultMeasurements);
    } else {
        health.faultConditionComplianceRate = 1.0;
    }
    
    // System health assessment
    health.systemHealthy = (health.overallComplianceRate > 0.95) && (health.criticalViolations == 0);
    health.faultRecoveryCapable = (health.faultConditionComplianceRate > 0.90) && 
                                 (health.violationsByFaultType[FaultCondition::MULTIPLE_FAULTS] < 5);
    
    return health;
}

void RealTimeFaultConstraintValidation::generateFaultComplianceReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        Logger::error("Failed to open fault compliance report file: " + filename);
        return;
    }
    
    auto health = getFaultTimingHealth();
    
    report << "=== DO-178C FAULT TIMING COMPLIANCE REPORT ===\n";
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n";
    report << "Overall Compliance Rate: " << (health.overallComplianceRate * 100.0) << "%\n";
    report << "Fault Condition Compliance Rate: " << (health.faultConditionComplianceRate * 100.0) << "%\n";
    report << "System Health: " << (health.systemHealthy ? "HEALTHY" : "UNHEALTHY") << "\n";
    report << "Fault Recovery Capable: " << (health.faultRecoveryCapable ? "YES" : "NO") << "\n";
    report << "Total Violations: " << health.totalViolations << "\n";
    report << "Critical Violations: " << health.criticalViolations << "\n";
    report << "Fault Condition Violations: " << health.faultConditionViolations << "\n\n";
    
    report << "=== Violations by Fault Type ===\n";
    for (const auto& [faultType, count] : health.violationsByFaultType) {
        report << faultConditionToString(faultType) << ": " << count << " violations\n";
    }
    
    report << "\n=== Violations by Component ===\n";
    for (const auto& [component, count] : health.violationsByComponent) {
        report << component << ": " << count << " violations\n";
    }
    
    report << "\n=== Fault Requirements ===\n";
    for (const auto& [reqId, req] : faultRequirements_) {
        report << "Requirement: " << reqId << "\n";
        report << "  Component: " << req.componentName << "\n";
        report << "  Function: " << req.functionName << "\n";
        report << "  Fault Condition: " << faultConditionToString(req.faultCondition) << "\n";
        report << "  Max Time: " << req.maxTimeMs << " ms\n";
        report << "  Normal Max Time: " << req.normalMaxTimeMs << " ms\n";
        report << "  Degradation Factor: " << req.degradationFactor << "\n";
        report << "  DAL: " << static_cast<int>(req.dal) << "\n";
        report << "  Enabled: " << (req.enabled ? "YES" : "NO") << "\n";
        report << "  Description: " << req.description << "\n\n";
    }
    
    report.close();
    Logger::info("Fault timing compliance report generated: " + filename);
}

void RealTimeFaultConstraintValidation::cleanupOldFaultMeasurements() {
    auto cutoffTime = std::chrono::high_resolution_clock::now() - std::chrono::hours(1);
    
    for (auto& [key, measurementList] : faultMeasurements_) {
        measurementList.erase(
            std::remove_if(measurementList.begin(), measurementList.end(),
                [cutoffTime](const FaultTimingMeasurement& m) {
                    return m.endTime < cutoffTime;
                }),
            measurementList.end());
    }
}

// =============================================================================
// FaultInjectionController Implementation
// =============================================================================

void RealTimeFaultConstraintValidation::FaultInjectionController::registerScenario(
    const FaultInjectionScenario& scenario) {
    std::lock_guard<std::mutex> lock(scenarioMutex_);
    scenarios_[scenario.scenarioId] = scenario;
    
    Logger::info("Registered fault injection scenario: " + scenario.scenarioId + 
             " (" + scenario.description + ")");
}

void RealTimeFaultConstraintValidation::FaultInjectionController::activateScenario(
    const std::string& scenarioId) {
    std::lock_guard<std::mutex> lock(scenarioMutex_);
    
    auto it = scenarios_.find(scenarioId);
    if (it == scenarios_.end()) {
        Logger::error("Unknown fault injection scenario: " + scenarioId);
        return;
    }
    
    it->second.active = true;
    it->second.startTime = std::chrono::system_clock::now();
    activeScenariosByType_[it->second.faultType].push_back(scenarioId);
    
    Logger::info("Activated fault injection scenario: " + scenarioId);
}

bool RealTimeFaultConstraintValidation::FaultInjectionController::isFaultActive(
    FaultCondition faultType) const {
    std::lock_guard<std::mutex> lock(scenarioMutex_);
    
    auto it = activeScenariosByType_.find(faultType);
    if (it == activeScenariosByType_.end()) {
        return false;
    }
    
    // Check if any scenarios of this type are currently active
    for (const std::string& scenarioId : it->second) {
        auto scenarioIt = scenarios_.find(scenarioId);
        if (scenarioIt != scenarios_.end() && scenarioIt->second.active) {
            auto now = std::chrono::system_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - scenarioIt->second.startTime);
            
            if (elapsed < scenarioIt->second.duration) {
                return true;
            }
        }
    }
    
    return false;
}

void RealTimeFaultConstraintValidation::FaultInjectionController::deactivateScenario(
    const std::string& scenarioId) {
    std::lock_guard<std::mutex> lock(scenarioMutex_);

    auto it = scenarios_.find(scenarioId);
    if (it == scenarios_.end()) {
        Logger::warning("Unknown fault injection scenario: " + scenarioId);
        return;
    }

    it->second.active = false;

    auto& scenarioList = activeScenariosByType_[it->second.faultType];
    scenarioList.erase(std::remove(scenarioList.begin(), scenarioList.end(), scenarioId),
                       scenarioList.end());

    Logger::info("Deactivated fault injection scenario: " + scenarioId);
}

void RealTimeFaultConstraintValidation::FaultInjectionController::deactivateAllScenarios() {
    std::lock_guard<std::mutex> lock(scenarioMutex_);

    for (auto& [id, scenario] : scenarios_) {
        scenario.active = false;
    }
    activeScenariosByType_.clear();

    Logger::info("Deactivated all fault injection scenarios");
}

double RealTimeFaultConstraintValidation::FaultInjectionController::getFaultSeverity(
    FaultCondition faultType) const {
    std::lock_guard<std::mutex> lock(scenarioMutex_);

    auto it = activeScenariosByType_.find(faultType);
    if (it == activeScenariosByType_.end() || it->second.empty()) {
        return 0.0;
    }

    double maxSeverity = 0.0;
    for (const std::string& scenarioId : it->second) {
        auto scenarioIt = scenarios_.find(scenarioId);
        if (scenarioIt != scenarios_.end() && scenarioIt->second.active) {
            maxSeverity = std::max(maxSeverity, scenarioIt->second.severity);
        }
    }

    return maxSeverity;
}

std::vector<RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario>
RealTimeFaultConstraintValidation::FaultInjectionController::getActiveScenarios() const {
    std::lock_guard<std::mutex> lock(scenarioMutex_);

    std::vector<FaultInjectionScenario> activeScenarios;
    for (const auto& [id, scenario] : scenarios_) {
        if (scenario.active) {
            activeScenarios.push_back(scenario);
        }
    }
    return activeScenarios;
}

void RealTimeFaultConstraintValidation::setSystemFaultCondition(FaultCondition fault) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    currentSystemFaults_.clear();
    if (fault != FaultCondition::NONE) {
        currentSystemFaults_.push_back(fault);
    }
}

void RealTimeFaultConstraintValidation::addSystemFaultCondition(FaultCondition fault) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    if (fault != FaultCondition::NONE &&
        std::find(currentSystemFaults_.begin(), currentSystemFaults_.end(), fault) == currentSystemFaults_.end()) {
        currentSystemFaults_.push_back(fault);
    }
}

void RealTimeFaultConstraintValidation::clearSystemFaultCondition(FaultCondition fault) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    currentSystemFaults_.erase(
        std::remove(currentSystemFaults_.begin(), currentSystemFaults_.end(), fault),
        currentSystemFaults_.end());
}

void RealTimeFaultConstraintValidation::clearAllSystemFaultConditions() {
    std::lock_guard<std::mutex> lock(dataMutex_);
    currentSystemFaults_.clear();
}

std::vector<RealTimeFaultConstraintValidation::FaultCondition>
RealTimeFaultConstraintValidation::getCurrentFaultConditions() const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    return currentSystemFaults_;
}

RealTimeFaultConstraintValidation::FaultTimingValidator
RealTimeFaultConstraintValidation::createFaultValidator(const std::string& componentName,
                                                        const std::string& functionName) {
    return FaultTimingValidator(componentName, functionName, this);
}

void RealTimeFaultConstraintValidation::enableFaultRequirement(const std::string& requirementId, bool enable) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    auto it = faultRequirements_.find(requirementId);
    if (it != faultRequirements_.end()) {
        it->second.enabled = enable;
    }
}

void RealTimeFaultConstraintValidation::setViolationCallback(
    std::function<void(const FaultTimingViolation&)> callback) {
    faultViolationCallback_ = callback;
}

std::vector<RealTimeFaultConstraintValidation::FaultTimingViolation>
RealTimeFaultConstraintValidation::getFaultViolations(FaultCondition faultCondition) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    if (faultCondition == FaultCondition::NONE) {
        return faultViolations_;
    }
    std::vector<FaultTimingViolation> filtered;
    for (const auto& v : faultViolations_) {
        if (v.faultCondition == faultCondition) {
            filtered.push_back(v);
        }
    }
    return filtered;
}

bool RealTimeFaultConstraintValidation::isSystemFaultRecoveryCapable() const {
    return getFaultTimingHealth().faultRecoveryCapable;
}

bool RealTimeFaultConstraintValidation::isComponentFaultTolerant(const std::string& componentName) const {
    auto health = getFaultTimingHealth();
    auto it = health.violationsByComponent.find(componentName);
    if (it == health.violationsByComponent.end()) {
        return true;
    }
    return it->second < 5;
}

void RealTimeFaultConstraintValidation::generateFaultTimingReport(const std::string& filename) const {
    generateFaultComplianceReport(filename);
}

void RealTimeFaultConstraintValidation::exportFaultViolationLog(const std::string& filename) const {
    std::ofstream log(filename);
    if (!log.is_open()) {
        Logger::error("Failed to open fault violation log file: " + filename);
        return;
    }

    for (const auto& v : faultViolations_) {
        log << v.timestamp.time_since_epoch().count() << ","
            << v.requirementId << ","
            << v.componentName << ","
            << v.functionName << ","
            << faultConditionToString(v.faultCondition) << ","
            << v.measuredTimeMs << ","
            << v.requiredTimeMs << ","
            << v.excessTimeMs << ","
            << (v.critical ? "CRITICAL" : "WARNING") << ","
            << (v.cascadingFailure ? "CASCADING" : "CONTAINED") << "\n";
    }
    log.close();
}

RealTimeFaultConstraintValidation::FaultInjectionController&
RealTimeFaultConstraintValidation::getFaultInjectionController() {
    return *faultInjectionController_;
}

void RealTimeFaultConstraintValidation::enableFaultInjectionMode(bool enable) {
    faultInjectionModeEnabled_ = enable;
    Logger::info("Fault injection mode " + std::string(enable ? "enabled" : "disabled"));
}

bool RealTimeFaultConstraintValidation::isFaultInjectionModeEnabled() const {
    return faultInjectionModeEnabled_;
}

// =============================================================================
// FCCFaultTimingValidation Implementation
// =============================================================================

std::mutex FCCFaultTimingValidation::faultBreakdownMutex_;
FCCFaultTimingValidation::FCCFaultTimingBreakdown FCCFaultTimingValidation::latestFaultBreakdown_{};
std::atomic<size_t> FCCFaultTimingValidation::faultViolations_{0};

void FCCFaultTimingValidation::initialize() {
    auto& validator = RealTimeFaultConstraintValidation::getInstance();

    {
        std::lock_guard<std::mutex> lock(faultBreakdownMutex_);
        latestFaultBreakdown_ = {};
        latestFaultBreakdown_.cycleTimeCompliant = true;
        latestFaultBreakdown_.loopDelayCompliant = true;
        latestFaultBreakdown_.degradedModeCompliant = true;
    }
    faultViolations_ = 0;

    RealTimeFaultConstraintValidation::FaultTimingRequirement normalCycleReq{};
    normalCycleReq.requirementId = "FCC-NORMAL-001";
    normalCycleReq.componentName = "FlightControlComputer";
    normalCycleReq.functionName = "controlLoop";
    normalCycleReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::NONE;
    normalCycleReq.maxTimeMs = 20.0;
    normalCycleReq.normalMaxTimeMs = 20.0;
    normalCycleReq.degradationFactor = 1.0;
    normalCycleReq.dal = DesignAssuranceLevel::DAL_A;
    normalCycleReq.description = "FCC cycle time during normal operation shall not exceed 20ms";
    normalCycleReq.maxRecoveryTimeMs = 0.0;
    normalCycleReq.maxDetectionTimeMs = 0.0;
    normalCycleReq.enabled = true;
    validator.registerFaultRequirement(normalCycleReq);

    RealTimeFaultConstraintValidation::FaultTimingRequirement normalLoopReq{};
    normalLoopReq.requirementId = "FCC-NORMAL-002";
    normalLoopReq.componentName = "FlightControlComputer";
    normalLoopReq.functionName = "sensorToActuatorLoop";
    normalLoopReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::NONE;
    normalLoopReq.maxTimeMs = 40.0;
    normalLoopReq.normalMaxTimeMs = 40.0;
    normalLoopReq.degradationFactor = 1.0;
    normalLoopReq.dal = DesignAssuranceLevel::DAL_A;
    normalLoopReq.description = "FCC sensor to actuator loop during normal operation shall not exceed 40ms";
    normalLoopReq.maxRecoveryTimeMs = 0.0;
    normalLoopReq.maxDetectionTimeMs = 0.0;
    normalLoopReq.enabled = true;
    validator.registerFaultRequirement(normalLoopReq);
    
    // FCC-FAULT-001: FCC cycle time under sensor failure (Section 1.2 + fault tolerance)
    RealTimeFaultConstraintValidation::FaultTimingRequirement sensorFailureReq;
    sensorFailureReq.requirementId = "FCC-FAULT-001";
    sensorFailureReq.componentName = "FlightControlComputer";
    sensorFailureReq.functionName = "controlLoop";
    sensorFailureReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE;
    sensorFailureReq.maxTimeMs = 24.0;           // 20% degradation allowed
    sensorFailureReq.normalMaxTimeMs = 20.0;
    sensorFailureReq.degradationFactor = 1.2;
    sensorFailureReq.dal = DesignAssuranceLevel::DAL_A;
    sensorFailureReq.description = "FCC cycle time under sensor failure shall not exceed 24ms";
    sensorFailureReq.maxRecoveryTimeMs = 1000.0; // 1 second to recover
    sensorFailureReq.maxDetectionTimeMs = 100.0; // 100ms to detect sensor failure
    sensorFailureReq.enabled = true;
    validator.registerFaultRequirement(sensorFailureReq);
    
    // FCC-FAULT-002: FCC cycle time under channel failure
    RealTimeFaultConstraintValidation::FaultTimingRequirement channelFailureReq;
    channelFailureReq.requirementId = "FCC-FAULT-002";
    channelFailureReq.componentName = "FlightControlComputer";
    channelFailureReq.functionName = "controlLoop";
    channelFailureReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::CHANNEL_FAILURE;
    channelFailureReq.maxTimeMs = 26.0;          // 30% degradation allowed
    channelFailureReq.normalMaxTimeMs = 20.0;
    channelFailureReq.degradationFactor = 1.3;
    channelFailureReq.dal = DesignAssuranceLevel::DAL_A;
    channelFailureReq.description = "FCC cycle time under channel failure shall not exceed 26ms";
    channelFailureReq.maxRecoveryTimeMs = 500.0; // 500ms to failover
    channelFailureReq.maxDetectionTimeMs = 50.0; // 50ms to detect channel failure
    channelFailureReq.enabled = true;
    validator.registerFaultRequirement(channelFailureReq);
    
    // FCC-FAULT-003: Total loop delay under fault conditions
    RealTimeFaultConstraintValidation::FaultTimingRequirement loopDelayFaultReq;
    loopDelayFaultReq.requirementId = "FCC-FAULT-003";
    loopDelayFaultReq.componentName = "FlightControlComputer";
    loopDelayFaultReq.functionName = "sensorToActuatorLoop";
    loopDelayFaultReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE;
    loopDelayFaultReq.maxTimeMs = 48.0;          // 20% degradation allowed
    loopDelayFaultReq.normalMaxTimeMs = 40.0;
    loopDelayFaultReq.degradationFactor = 1.2;
    loopDelayFaultReq.dal = DesignAssuranceLevel::DAL_A;
    loopDelayFaultReq.description = "Total loop delay under fault shall not exceed 48ms";
    loopDelayFaultReq.maxRecoveryTimeMs = 1000.0;
    loopDelayFaultReq.maxDetectionTimeMs = 100.0;
    loopDelayFaultReq.enabled = true;
    validator.registerFaultRequirement(loopDelayFaultReq);
    
    Logger::info("FCCFaultTimingValidation initialized with fault timing requirements");
}

void FCCFaultTimingValidation::validateFaultCycleTime(double cycleTimeMs, 
    RealTimeFaultConstraintValidation::FaultCondition fault) {
    
    double limit = (fault == RealTimeFaultConstraintValidation::FaultCondition::NONE) ? 20.0 : 
                   (fault == RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE) ? 24.0 : 26.0;
    
    if (cycleTimeMs > limit) {
        faultViolations_++;
        Logger::error("FCC fault cycle time violation: " + std::to_string(cycleTimeMs) + 
                 "ms > " + std::to_string(limit) + "ms limit under " + 
                 RealTimeFaultConstraintValidation::getInstance().faultConditionToString(fault));
    }
    
    // Update latest breakdown
    std::lock_guard<std::mutex> lock(faultBreakdownMutex_);
    latestFaultBreakdown_.faultCycleTime = cycleTimeMs;
    latestFaultBreakdown_.activeFault = fault;
    latestFaultBreakdown_.cycleTimeCompliant = cycleTimeMs <= limit;
}

void FCCFaultTimingValidation::validateFaultLoopDelay(double loopDelayMs,
    RealTimeFaultConstraintValidation::FaultCondition fault) {

    double limit = (fault == RealTimeFaultConstraintValidation::FaultCondition::NONE) ? 40.0 :
                   (fault == RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE) ? 48.0 : 52.0;

    if (loopDelayMs > limit) {
        faultViolations_++;
        Logger::error("FCC fault loop delay violation: " + std::to_string(loopDelayMs) +
                 "ms > " + std::to_string(limit) + "ms limit under " +
                 RealTimeFaultConstraintValidation::getInstance().faultConditionToString(fault));
    }

    std::lock_guard<std::mutex> lock(faultBreakdownMutex_);
    latestFaultBreakdown_.faultLoopDelay = loopDelayMs;
    latestFaultBreakdown_.loopDelayCompliant = loopDelayMs <= limit;
}

void FCCFaultTimingValidation::recordChannelFailover(double failoverTimeMs) {
    std::lock_guard<std::mutex> lock(faultBreakdownMutex_);
    latestFaultBreakdown_.channelFailoverTimeMs = failoverTimeMs;
}

FCCFaultTimingValidation::FCCFaultTimingBreakdown FCCFaultTimingValidation::getLatestFaultBreakdown() {
    std::lock_guard<std::mutex> lock(faultBreakdownMutex_);
    return latestFaultBreakdown_;
}

bool FCCFaultTimingValidation::isFaultTimingCompliant() {
    std::lock_guard<std::mutex> lock(faultBreakdownMutex_);
    return latestFaultBreakdown_.cycleTimeCompliant &&
           latestFaultBreakdown_.loopDelayCompliant &&
           latestFaultBreakdown_.degradedModeCompliant;
}

// =============================================================================
// FEPFaultTimingValidation Implementation
// =============================================================================

std::mutex FEPFaultTimingValidation::fepFaultMutex_;
std::vector<FEPFaultTimingValidation::FEPFaultInterventionTiming> FEPFaultTimingValidation::faultInterventionHistory_;
std::atomic<size_t> FEPFaultTimingValidation::faultInterventionViolations_{0};

void FEPFaultTimingValidation::initialize() {
    auto& validator = RealTimeFaultConstraintValidation::getInstance();

    {
        std::lock_guard<std::mutex> lock(fepFaultMutex_);
        faultInterventionHistory_.clear();
    }
    faultInterventionViolations_ = 0;

    RealTimeFaultConstraintValidation::FaultTimingRequirement normalInterventionReq{};
    normalInterventionReq.requirementId = "FEP-NORMAL-001";
    normalInterventionReq.componentName = "FlightEnvelopeProtection";
    normalInterventionReq.functionName = "processEnvelopeViolation";
    normalInterventionReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::NONE;
    normalInterventionReq.maxTimeMs = 200.0;
    normalInterventionReq.normalMaxTimeMs = 200.0;
    normalInterventionReq.degradationFactor = 1.0;
    normalInterventionReq.dal = DesignAssuranceLevel::DAL_A;
    normalInterventionReq.description = "FEP intervention during normal operation shall not exceed 200ms";
    normalInterventionReq.maxRecoveryTimeMs = 0.0;
    normalInterventionReq.maxDetectionTimeMs = 0.0;
    normalInterventionReq.enabled = true;
    validator.registerFaultRequirement(normalInterventionReq);
    
    // FEP-FAULT-001: FEP intervention under sensor failure (Section 4.2)
    RealTimeFaultConstraintValidation::FaultTimingRequirement fepSensorFailureReq;
    fepSensorFailureReq.requirementId = "FEP-FAULT-001";
    fepSensorFailureReq.componentName = "FlightEnvelopeProtection";
    fepSensorFailureReq.functionName = "processEnvelopeViolation";
    fepSensorFailureReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE;
    fepSensorFailureReq.maxTimeMs = 240.0;       // 20% degradation from 200ms
    fepSensorFailureReq.normalMaxTimeMs = 200.0;
    fepSensorFailureReq.degradationFactor = 1.2;
    fepSensorFailureReq.dal = DesignAssuranceLevel::DAL_A;
    fepSensorFailureReq.description = "FEP intervention under sensor failure shall occur within 240ms";
    fepSensorFailureReq.maxRecoveryTimeMs = 2000.0; // 2 seconds to recover envelope protection
    fepSensorFailureReq.maxDetectionTimeMs = 50.0;  // 50ms to detect envelope violation
    fepSensorFailureReq.enabled = true;
    validator.registerFaultRequirement(fepSensorFailureReq);
    
    // FEP-FAULT-002: FEP intervention under processing overload
    RealTimeFaultConstraintValidation::FaultTimingRequirement fepOverloadReq;
    fepOverloadReq.requirementId = "FEP-FAULT-002";
    fepOverloadReq.componentName = "FlightEnvelopeProtection";
    fepOverloadReq.functionName = "processEnvelopeViolation";
    fepOverloadReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::PROCESSING_OVERLOAD;
    fepOverloadReq.maxTimeMs = 300.0;            // 50% degradation allowed under high load
    fepOverloadReq.normalMaxTimeMs = 200.0;
    fepOverloadReq.degradationFactor = 1.5;
    fepOverloadReq.dal = DesignAssuranceLevel::DAL_A;
    fepOverloadReq.description = "FEP intervention under processing overload shall occur within 300ms";
    fepOverloadReq.maxRecoveryTimeMs = 3000.0;   // 3 seconds to reduce processing load
    fepOverloadReq.maxDetectionTimeMs = 100.0;   // 100ms to detect overload condition
    fepOverloadReq.enabled = true;
    validator.registerFaultRequirement(fepOverloadReq);
    
    Logger::info("FEPFaultTimingValidation initialized with fault timing requirements");
}

void FEPFaultTimingValidation::validateFaultIntervention(const FEPFaultInterventionTiming& timing) {
    std::lock_guard<std::mutex> lock(fepFaultMutex_);

    FEPFaultInterventionTiming validatedTiming = timing;
    double requirementLimit = 200.0;
    if (timing.activeFault == FaultCondition::SENSOR_FAILURE) {
        requirementLimit = 240.0;
    } else if (timing.activeFault == FaultCondition::PROCESSING_OVERLOAD) {
        requirementLimit = 300.0;
    }
    validatedTiming.interventionCompliant = timing.faultInterventionTimeMs <= requirementLimit;
    validatedTiming.degradedModeCompliant = timing.faultInterventionTimeMs <= requirementLimit;
    faultInterventionHistory_.push_back(validatedTiming);
    
    if (!validatedTiming.interventionCompliant) {
        faultInterventionViolations_++;
        Logger::error("FEP fault intervention timing violation: " + 
                 std::to_string(validatedTiming.faultInterventionTimeMs) + "ms for " + 
                 validatedTiming.envelopeParameter + " under fault condition");
    }
    
    if (!validatedTiming.degradedModeCompliant) {
        Logger::warning("FEP degraded mode timing concern: " + 
                   std::to_string(validatedTiming.faultInterventionTimeMs) + "ms exceeds preferred degraded timing");
    }
}

bool FEPFaultTimingValidation::isFaultInterventionCompliant() {
    std::lock_guard<std::mutex> lock(fepFaultMutex_);
    
    if (faultInterventionHistory_.empty()) {
        return true;
    }
    
    // Check last 100 interventions for compliance
    size_t recentCount = std::min(faultInterventionHistory_.size(), size_t(100));
    size_t compliantCount = 0;
    
    for (size_t i = faultInterventionHistory_.size() - recentCount; i < faultInterventionHistory_.size(); i++) {
        if (faultInterventionHistory_[i].interventionCompliant) {
            compliantCount++;
        }
    }
    
    return (static_cast<double>(compliantCount) / recentCount) >= 0.95; // 95% compliance required
}

std::vector<FEPFaultTimingValidation::FEPFaultInterventionTiming> 
FEPFaultTimingValidation::getFaultInterventionHistory() {
    std::lock_guard<std::mutex> lock(fepFaultMutex_);
    return faultInterventionHistory_;
}

// =============================================================================
// SensorFaultTimingValidation Implementation
// =============================================================================

std::mutex SensorFaultTimingValidation::sensorFaultMutex_;
std::map<std::string, std::vector<SensorFaultTimingValidation::SensorFaultTiming>> 
    SensorFaultTimingValidation::sensorFaultHistory_;
std::atomic<size_t> SensorFaultTimingValidation::sensorFaultViolations_{0};

void SensorFaultTimingValidation::initialize() {
    auto& validator = RealTimeFaultConstraintValidation::getInstance();

    {
        std::lock_guard<std::mutex> lock(sensorFaultMutex_);
        sensorFaultHistory_.clear();
    }
    sensorFaultViolations_ = 0;

    RealTimeFaultConstraintValidation::FaultTimingRequirement normalProcessingReq{};
    normalProcessingReq.requirementId = "SENS-NORMAL-001";
    normalProcessingReq.componentName = "SensorInterface";
    normalProcessingReq.functionName = "processSensorData";
    normalProcessingReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::NONE;
    normalProcessingReq.maxTimeMs = 25.0;
    normalProcessingReq.normalMaxTimeMs = 25.0;
    normalProcessingReq.degradationFactor = 1.0;
    normalProcessingReq.dal = DesignAssuranceLevel::DAL_A;
    normalProcessingReq.description = "Sensor processing during normal operation shall not exceed 25ms";
    normalProcessingReq.maxRecoveryTimeMs = 0.0;
    normalProcessingReq.maxDetectionTimeMs = 0.0;
    normalProcessingReq.enabled = true;
    validator.registerFaultRequirement(normalProcessingReq);
    
    // SENS-FAULT-001: Sensor processing under primary sensor failure (Section 3.2)
    RealTimeFaultConstraintValidation::FaultTimingRequirement sensorProcessingFailureReq;
    sensorProcessingFailureReq.requirementId = "SENS-FAULT-001";
    sensorProcessingFailureReq.componentName = "SensorInterface";
    sensorProcessingFailureReq.functionName = "processSensorData";
    sensorProcessingFailureReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE;
    sensorProcessingFailureReq.maxTimeMs = 30.0;        // 40Hz becomes 33Hz under fault (30ms)
    sensorProcessingFailureReq.normalMaxTimeMs = 25.0;  // Normal 40Hz = 25ms
    sensorProcessingFailureReq.degradationFactor = 1.2;
    sensorProcessingFailureReq.dal = DesignAssuranceLevel::DAL_A;
    sensorProcessingFailureReq.description = "Sensor processing under failure shall maintain 33Hz minimum";
    sensorProcessingFailureReq.maxRecoveryTimeMs = 500.0;  // 500ms to switch to backup sensor
    sensorProcessingFailureReq.maxDetectionTimeMs = 200.0; // 200ms to detect sensor failure
    sensorProcessingFailureReq.enabled = true;
    validator.registerFaultRequirement(sensorProcessingFailureReq);
    
    // SENS-FAULT-002: Sensor pipeline latency under degraded conditions (Section 3.2)
    RealTimeFaultConstraintValidation::FaultTimingRequirement sensorLatencyDegradedReq;
    sensorLatencyDegradedReq.requirementId = "SENS-FAULT-002";
    sensorLatencyDegradedReq.componentName = "SensorInterface";
    sensorLatencyDegradedReq.functionName = "sensorPipeline";
    sensorLatencyDegradedReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::SENSOR_DEGRADED;
    sensorLatencyDegradedReq.maxTimeMs = 60.0;         // 20% degradation from 50ms
    sensorLatencyDegradedReq.normalMaxTimeMs = 50.0;
    sensorLatencyDegradedReq.degradationFactor = 1.2;
    sensorLatencyDegradedReq.dal = DesignAssuranceLevel::DAL_A;
    sensorLatencyDegradedReq.description = "Sensor pipeline latency under degraded conditions shall not exceed 60ms";
    sensorLatencyDegradedReq.maxRecoveryTimeMs = 1000.0; // 1 second to restore normal operation
    sensorLatencyDegradedReq.maxDetectionTimeMs = 100.0; // 100ms to detect degraded condition
    sensorLatencyDegradedReq.enabled = true;
    validator.registerFaultRequirement(sensorLatencyDegradedReq);
    
    // SENS-FAULT-003: Fault detection timing under multiple sensor failures
    RealTimeFaultConstraintValidation::FaultTimingRequirement sensorFaultDetectionReq;
    sensorFaultDetectionReq.requirementId = "SENS-FAULT-003";
    sensorFaultDetectionReq.componentName = "SensorInterface";
    sensorFaultDetectionReq.functionName = "faultDetection";
    sensorFaultDetectionReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::MULTIPLE_FAULTS;
    sensorFaultDetectionReq.maxTimeMs = 500.0;         // Extended detection time under multiple faults
    sensorFaultDetectionReq.normalMaxTimeMs = 200.0;
    sensorFaultDetectionReq.degradationFactor = 2.5;
    sensorFaultDetectionReq.dal = DesignAssuranceLevel::DAL_A;
    sensorFaultDetectionReq.description = "Sensor fault detection under multiple failures shall complete within 500ms";
    sensorFaultDetectionReq.maxRecoveryTimeMs = 2000.0; // 2 seconds to establish valid sensor configuration
    sensorFaultDetectionReq.maxDetectionTimeMs = 500.0; // Same as execution time for this function
    sensorFaultDetectionReq.enabled = true;
    validator.registerFaultRequirement(sensorFaultDetectionReq);
    
    Logger::info("SensorFaultTimingValidation initialized with fault timing requirements");
}

void SensorFaultTimingValidation::validateSensorFaultTiming(const SensorFaultTiming& timing) {
    std::lock_guard<std::mutex> lock(sensorFaultMutex_);
    sensorFaultHistory_[timing.sensorType].push_back(timing);
    
    if (!timing.processingCompliant || !timing.latencyCompliant || !timing.faultDetectionCompliant) {
        sensorFaultViolations_++;
        Logger::error("Sensor fault timing violation for " + timing.sensorType + 
                 " - Processing: " + (timing.processingCompliant ? "OK" : "FAIL") +
                 ", Latency: " + (timing.latencyCompliant ? "OK" : "FAIL") +
                 ", Fault Detection: " + (timing.faultDetectionCompliant ? "OK" : "FAIL"));
    }
    
    if (!timing.redundancySwitchSuccessful) {
        Logger::warning("Sensor redundancy switch failed for " + timing.sensorType + 
                   " in " + std::to_string(timing.redundancySwitchTimeMs) + "ms");
    }
}

bool SensorFaultTimingValidation::isSensorFaultTimingCompliant(const std::string& sensorType) {
    std::lock_guard<std::mutex> lock(sensorFaultMutex_);
    
    if (sensorType.empty()) {
        // Check overall compliance across all sensor types
        size_t totalMeasurements = 0;
        size_t compliantMeasurements = 0;
        
        for (const auto& [type, measurements] : sensorFaultHistory_) {
            totalMeasurements += measurements.size();
            compliantMeasurements += std::count_if(measurements.begin(), measurements.end(),
                [](const SensorFaultTiming& t) { 
                    return t.processingCompliant && t.latencyCompliant && t.faultDetectionCompliant; 
                });
        }
        
        if (totalMeasurements == 0) return true;
        return (static_cast<double>(compliantMeasurements) / totalMeasurements) >= 0.95;
    } else {
        // Check specific sensor type
        auto it = sensorFaultHistory_.find(sensorType);
        if (it == sensorFaultHistory_.end()) return true;
        
        const auto& measurements = it->second;
        size_t compliantMeasurements = std::count_if(measurements.begin(), measurements.end(),
            [](const SensorFaultTiming& t) { 
                return t.processingCompliant && t.latencyCompliant && t.faultDetectionCompliant; 
            });
        
        return (static_cast<double>(compliantMeasurements) / measurements.size()) >= 0.95;
    }
}

std::vector<SensorFaultTimingValidation::SensorFaultTiming> 
SensorFaultTimingValidation::getSensorFaultHistory() {
    std::lock_guard<std::mutex> lock(sensorFaultMutex_);
    
    std::vector<SensorFaultTiming> allHistory;
    for (const auto& [type, measurements] : sensorFaultHistory_) {
        allHistory.insert(allHistory.end(), measurements.begin(), measurements.end());
    }
    
    return allHistory;
}

// =============================================================================
// StallProtectionFaultTimingValidation Implementation
// =============================================================================

std::mutex StallProtectionFaultTimingValidation::stallFaultMutex_;
std::vector<StallProtectionFaultTimingValidation::StallProtectionFaultTiming> 
    StallProtectionFaultTimingValidation::stallFaultHistory_;
std::atomic<size_t> StallProtectionFaultTimingValidation::stallFaultViolations_{0};

void StallProtectionFaultTimingValidation::initialize() {
    auto& validator = RealTimeFaultConstraintValidation::getInstance();

    {
        std::lock_guard<std::mutex> lock(stallFaultMutex_);
        stallFaultHistory_.clear();
    }
    stallFaultViolations_ = 0;

    RealTimeFaultConstraintValidation::FaultTimingRequirement normalWarningReq{};
    normalWarningReq.requirementId = "STALL-NORMAL-001";
    normalWarningReq.componentName = "StallProtection";
    normalWarningReq.functionName = "processStallWarning";
    normalWarningReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::NONE;
    normalWarningReq.maxTimeMs = 5000.0;
    normalWarningReq.normalMaxTimeMs = 5000.0;
    normalWarningReq.degradationFactor = 1.0;
    normalWarningReq.dal = DesignAssuranceLevel::DAL_A;
    normalWarningReq.description = "Stall warning during normal operation shall not exceed 5000ms";
    normalWarningReq.maxRecoveryTimeMs = 0.0;
    normalWarningReq.maxDetectionTimeMs = 0.0;
    normalWarningReq.enabled = true;
    validator.registerFaultRequirement(normalWarningReq);
    
    // STALL-FAULT-001: Stall warning under AoA sensor failure (Section 5.2)
    RealTimeFaultConstraintValidation::FaultTimingRequirement stallWarningFailureReq;
    stallWarningFailureReq.requirementId = "STALL-FAULT-001";
    stallWarningFailureReq.componentName = "StallProtection";
    stallWarningFailureReq.functionName = "processStallWarning";
    stallWarningFailureReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::SENSOR_FAILURE;
    stallWarningFailureReq.maxTimeMs = 6000.0;      // 5-knot margin becomes 6-knot margin (3.6s at 0.6 kts/s)
    stallWarningFailureReq.normalMaxTimeMs = 5000.0; // Normal 5-knot margin (3s warning)
    stallWarningFailureReq.degradationFactor = 1.2;
    stallWarningFailureReq.dal = DesignAssuranceLevel::DAL_A;
    stallWarningFailureReq.description = "Stall warning under AoA sensor failure shall maintain 6-knot margin";
    stallWarningFailureReq.maxRecoveryTimeMs = 2000.0; // 2 seconds to switch to backup AoA
    stallWarningFailureReq.maxDetectionTimeMs = 500.0; // 500ms to detect AoA sensor failure
    stallWarningFailureReq.enabled = true;
    validator.registerFaultRequirement(stallWarningFailureReq);
    
    // STALL-FAULT-002: Stick pusher activation under degraded conditions (Section 5.2)
    RealTimeFaultConstraintValidation::FaultTimingRequirement stallPusherDegradedReq;
    stallPusherDegradedReq.requirementId = "STALL-FAULT-002";
    stallPusherDegradedReq.componentName = "StallProtection";
    stallPusherDegradedReq.functionName = "activateStickPusher";
    stallPusherDegradedReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::SENSOR_DEGRADED;
    stallPusherDegradedReq.maxTimeMs = 1200.0;       // 20% degradation from 1000ms
    stallPusherDegradedReq.normalMaxTimeMs = 1000.0;
    stallPusherDegradedReq.degradationFactor = 1.2;
    stallPusherDegradedReq.dal = DesignAssuranceLevel::DAL_A;
    stallPusherDegradedReq.description = "Stick pusher activation under degraded conditions shall occur within 1.2s";
    stallPusherDegradedReq.maxRecoveryTimeMs = 3000.0; // 3 seconds to recover from stall condition
    stallPusherDegradedReq.maxDetectionTimeMs = 200.0; // 200ms to detect critical AoA
    stallPusherDegradedReq.enabled = true;
    validator.registerFaultRequirement(stallPusherDegradedReq);
    
    // STALL-FAULT-003: Stall recovery under multiple fault conditions
    RealTimeFaultConstraintValidation::FaultTimingRequirement stallRecoveryMultipleReq;
    stallRecoveryMultipleReq.requirementId = "STALL-FAULT-003";
    stallRecoveryMultipleReq.componentName = "StallProtection";
    stallRecoveryMultipleReq.functionName = "stallRecovery";
    stallRecoveryMultipleReq.faultCondition = RealTimeFaultConstraintValidation::FaultCondition::MULTIPLE_FAULTS;
    stallRecoveryMultipleReq.maxTimeMs = 5000.0;      // 5 seconds for full stall recovery under multiple faults
    stallRecoveryMultipleReq.normalMaxTimeMs = 3000.0; // Normal recovery in 3 seconds
    stallRecoveryMultipleReq.degradationFactor = 1.67;
    stallRecoveryMultipleReq.dal = DesignAssuranceLevel::DAL_A;
    stallRecoveryMultipleReq.description = "Stall recovery under multiple faults shall complete within 5s";
    stallRecoveryMultipleReq.maxRecoveryTimeMs = 5000.0; // Same as execution time for this function
    stallRecoveryMultipleReq.maxDetectionTimeMs = 1000.0; // 1 second to assess multiple fault impact
    stallRecoveryMultipleReq.enabled = true;
    validator.registerFaultRequirement(stallRecoveryMultipleReq);
    
    Logger::info("StallProtectionFaultTimingValidation initialized with fault timing requirements");
}

void StallProtectionFaultTimingValidation::validateStallProtectionFaultTiming(
    const StallProtectionFaultTiming& timing) {
    std::lock_guard<std::mutex> lock(stallFaultMutex_);
    stallFaultHistory_.push_back(timing);
    
    if (!timing.warningCompliant || !timing.pusherCompliant) {
        stallFaultViolations_++;
        Logger::error(std::string("Stall protection fault timing violation - Warning: ") +
                 (timing.warningCompliant ? "OK" : "FAIL") +
                 " (" + std::to_string(timing.faultWarningTimeMs) + "ms), Pusher: " +
                 (timing.pusherCompliant ? "OK" : "FAIL") +
                 " (" + std::to_string(timing.faultPusherTimeMs) + "ms)");
    }
    
    if (!timing.degradedModeCompliant) {
        Logger::warning("Stall protection degraded mode timing concern: system operating near limits");
    }
}

bool StallProtectionFaultTimingValidation::isStallProtectionFaultCompliant() {
    std::lock_guard<std::mutex> lock(stallFaultMutex_);
    
    if (stallFaultHistory_.empty()) {
        return true;
    }
    
    // Check last 50 measurements for compliance
    size_t recentCount = std::min(stallFaultHistory_.size(), size_t(50));
    size_t compliantCount = 0;
    
    for (size_t i = stallFaultHistory_.size() - recentCount; i < stallFaultHistory_.size(); i++) {
        if (stallFaultHistory_[i].warningCompliant && stallFaultHistory_[i].pusherCompliant) {
            compliantCount++;
        }
    }
    
    return (static_cast<double>(compliantCount) / recentCount) >= 0.95; // 95% compliance required
}

std::vector<StallProtectionFaultTimingValidation::StallProtectionFaultTiming> 
StallProtectionFaultTimingValidation::getStallFaultHistory() {
    std::lock_guard<std::mutex> lock(stallFaultMutex_);
    return stallFaultHistory_;
}

// =============================================================================
// Initialization Function
// =============================================================================

void RealTimeFaultConstraintValidation::initializeAllFaultRequirements(
    RealTimeFaultConstraintValidation& validator) {

    validator.reset();
    
    FCCFaultTimingValidation::initialize();
    FEPFaultTimingValidation::initialize();
    SensorFaultTimingValidation::initialize();
    StallProtectionFaultTimingValidation::initialize();
    
    Logger::info("All fault timing requirements initialized for DO-178C DAL A compliance");
}

} // namespace ap
