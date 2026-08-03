#include "timing_analysis_tools.h"
#include "logger.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <thread>
#include <set>

using ap::Logger;

// TimingProfiler implementation
TimingAnalysisTools::TimingProfiler::TimingProfiler(
    const std::string& functionName, TimingAnalysisTools* tools)
    : functionName_(functionName)
    , tools_(tools)
    , startTime_(std::chrono::high_resolution_clock::now())
    , cacheHits_(0)
    , cacheMisses_(0)
    , contextSwitches_(0) {
    // Record CPU time at start
    startCpuTime_ = std::chrono::high_resolution_clock::now();
}

TimingAnalysisTools::TimingProfiler::~TimingProfiler() {
    auto measurement = getMeasurement();
    if (tools_) {
        tools_->recordTiming(functionName_, measurement);
    }
}

void TimingAnalysisTools::TimingProfiler::enterSection(const std::string& sectionName) {
    sectionTimings_[sectionName].enterTime = std::chrono::high_resolution_clock::now();
}

void TimingAnalysisTools::TimingProfiler::exitSection(const std::string& sectionName) {
    auto now = std::chrono::high_resolution_clock::now();
    auto it = sectionTimings_.find(sectionName);
    if (it != sectionTimings_.end()) {
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
            now - it->second.enterTime).count() / 1000.0;
        it->second.accumulatedTime += duration;
        it->second.count++;
    }
}

void TimingAnalysisTools::TimingProfiler::recordBranch(const std::string& branchId, bool taken) {
    branchCoverage_[branchId + (taken ? "_taken" : "_not_taken")]++;
    executionPath_ += branchId + (taken ? "T" : "F") + ";";
}

void TimingAnalysisTools::TimingProfiler::recordLoop(const std::string& loopId, size_t iterations) {
    loopIterations_[loopId].push_back(iterations);
    executionPath_ += loopId + "[" + std::to_string(iterations) + "];";
}

void TimingAnalysisTools::TimingProfiler::recordCacheStats(size_t hits, size_t misses) {
    cacheHits_ += hits;
    cacheMisses_ += misses;
}

TimingAnalysisTools::TimingMeasurement TimingAnalysisTools::TimingProfiler::getMeasurement() const {
    auto endTime = std::chrono::high_resolution_clock::now();
    auto endCpuTime = std::chrono::high_resolution_clock::now();
    
    TimingMeasurement measurement;
    measurement.timestamp = endTime;
    measurement.executionTime = std::chrono::duration_cast<std::chrono::microseconds>(
        endTime - startTime_).count() / 1000.0;
    measurement.cpuTime = std::chrono::duration_cast<std::chrono::microseconds>(
        endCpuTime - startCpuTime_).count() / 1000.0;
    measurement.waitTime = measurement.executionTime - measurement.cpuTime;
    measurement.contextSwitches = contextSwitches_;
    measurement.cacheStats = cacheHits_ + cacheMisses_;
    measurement.executionPath = executionPath_;
    
    return measurement;
}

// StaticAnalyzer implementation
void TimingAnalysisTools::StaticAnalyzer::addCodeBlock(const CodeBlock& block) {
    if (cfg_.blocks.empty()) {
        cfg_.entryBlock = block.blockId;
    }
    cfg_.blocks[block.blockId] = block;
}

void TimingAnalysisTools::StaticAnalyzer::addEdge(const std::string& from, const std::string& to) {
    cfg_.edges[from].push_back(to);
}

double TimingAnalysisTools::StaticAnalyzer::calculateWCET() const {
    wcetCache_.clear();
    
    // Simple WCET calculation using longest path
    // In a real implementation, this would use more sophisticated algorithms
    std::function<double(const std::string&, std::set<std::string>&)> calculatePath;
    calculatePath = [&](const std::string& blockId, std::set<std::string>& visited) -> double {
        if (visited.find(blockId) != visited.end()) {
            return 0.0; // Avoid cycles
        }
        
        visited.insert(blockId);
        
        auto it = wcetCache_.find(blockId);
        if (it != wcetCache_.end()) {
            return it->second;
        }
        
        auto blockIt = cfg_.blocks.find(blockId);
        if (blockIt == cfg_.blocks.end()) {
            return 0.0;
        }
        
        double blockTime = blockIt->second.worstCaseTime;
        if (blockIt->second.hasLoop) {
            blockTime *= blockIt->second.maxIterations;
        }
        
        double maxSuccessorTime = 0.0;
        auto edgeIt = cfg_.edges.find(blockId);
        if (edgeIt != cfg_.edges.end()) {
            for (const auto& successor : edgeIt->second) {
                double successorTime = calculatePath(successor, visited);
                maxSuccessorTime = std::max(maxSuccessorTime, successorTime);
            }
        }
        
        visited.erase(blockId);
        double totalTime = blockTime + maxSuccessorTime;
        wcetCache_[blockId] = totalTime;
        
        return totalTime;
    };
    
    std::set<std::string> visited;
    return calculatePath(cfg_.entryBlock, visited) / 1000.0; // Convert to milliseconds
}

std::vector<std::string> TimingAnalysisTools::StaticAnalyzer::findCriticalPath() const {
    std::vector<std::string> criticalPath;
    std::string current = cfg_.entryBlock;

    if (current.empty() || cfg_.blocks.find(current) == cfg_.blocks.end()) {
        return criticalPath;
    }

    const auto calculateFrom = [this](const std::string& start) {
        std::function<double(const std::string&, std::set<std::string>&)> calculatePath;
        calculatePath = [&](const std::string& blockId, std::set<std::string>& visited) -> double {
            if (visited.find(blockId) != visited.end()) {
                return 0.0;
            }

            const auto block = cfg_.blocks.find(blockId);
            if (block == cfg_.blocks.end()) {
                return 0.0;
            }

            visited.insert(blockId);
            double blockTime = block->second.worstCaseTime;
            if (block->second.hasLoop) {
                blockTime *= block->second.maxIterations;
            }

            double successorTime = 0.0;
            const auto edges = cfg_.edges.find(blockId);
            if (edges != cfg_.edges.end()) {
                for (const auto& successor : edges->second) {
                    successorTime = std::max(successorTime, calculatePath(successor, visited));
                }
            }

            visited.erase(blockId);
            return blockTime + successorTime;
        };

        std::set<std::string> visited;
        return calculatePath(start, visited);
    };
    
    while (true) {
        criticalPath.push_back(current);
        
        auto edgeIt = cfg_.edges.find(current);
        if (edgeIt == cfg_.edges.end() || edgeIt->second.empty()) {
            break;
        }
        
        // Find the successor with maximum WCET
        std::string maxSuccessor;
        double maxTime = 0.0;
        
        for (const auto& successor : edgeIt->second) {
            const double time = calculateFrom(successor);
            if (time > maxTime) {
                maxTime = time;
                maxSuccessor = successor;
            }
        }
        
        if (maxSuccessor.empty()) break;
        current = maxSuccessor;
    }
    
    return criticalPath;
}

// TimingAnalysisTools implementation
TimingAnalysisTools::TimingAnalysisTools()
    : confidenceLevel_(0.95)
    , globalSafetyMargin_(0.2)
    , deadlineMonitoringEnabled_(false)
    , perfTools_(PerformanceMeasurementTools::getInstance()) {
}

TimingAnalysisTools& TimingAnalysisTools::getInstance() {
    static TimingAnalysisTools instance;
    return instance;
}

void TimingAnalysisTools::registerTimingRequirement(const TimingRequirement& requirement) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    requirements_[requirement.functionName].push_back(requirement);
}

std::vector<TimingAnalysisTools::TimingRequirement> 
TimingAnalysisTools::getRequirements(const std::string& functionName) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    auto it = requirements_.find(functionName);
    if (it != requirements_.end()) {
        return it->second;
    }
    return {};
}

void TimingAnalysisTools::recordTiming(const std::string& functionName, 
                                     const TimingMeasurement& measurement) {
    std::function<void(const std::string&, double)> deadline_callback;
    double deadline_overrun = 0.0;

    {
        std::lock_guard<std::mutex> lock(dataMutex_);
        measurements_[functionName].push_back(measurement);

        if (deadlineMonitoringEnabled_) {
            const auto deadline = deadlineAnalyses_.find(functionName);
            const bool deadline_missed = deadline != deadlineAnalyses_.end() &&
                measurement.executionTime > deadline->second.deadline;

            checkDeadlines(functionName, measurement.executionTime);

            if (deadline_missed && deadlineMissCallback_) {
                deadline_callback = deadlineMissCallback_;
                deadline_overrun = measurement.executionTime - deadline->second.deadline;
            }
        }
    }

    if (deadline_callback) {
        deadline_callback(functionName, deadline_overrun);
    }
}

TimingAnalysisTools::TimingProfiler 
TimingAnalysisTools::createProfiler(const std::string& functionName) {
    return TimingProfiler(functionName, this);
}

TimingAnalysisTools::TimingAnalysisResult 
TimingAnalysisTools::analyzeFunction(const std::string& functionName, AnalysisMethod method) {
    switch (method) {
        case AnalysisMethod::STATIC_ANALYSIS:
            return performStaticAnalysis(functionName);
        case AnalysisMethod::DYNAMIC_MEASUREMENT:
            return performDynamicAnalysis(functionName);
        case AnalysisMethod::HYBRID_ANALYSIS:
            return performHybridAnalysis(functionName);
        case AnalysisMethod::PROBABILISTIC:
            return performProbabilisticAnalysis(functionName);
        default:
            return performDynamicAnalysis(functionName);
    }
}

TimingAnalysisTools::TimingAnalysisResult 
TimingAnalysisTools::performDynamicAnalysis(const std::string& functionName) {
    TimingAnalysisResult result;
    result.functionName = functionName;
    result.method = AnalysisMethod::DYNAMIC_MEASUREMENT;

    std::vector<TimingMeasurement> measurements;
    std::vector<TimingRequirement> requirements;
    {
        std::lock_guard<std::mutex> lock(dataMutex_);
        const auto measurement_it = measurements_.find(functionName);
        if (measurement_it != measurements_.end()) {
            measurements = measurement_it->second;
        }

        const auto requirement_it = requirements_.find(functionName);
        if (requirement_it != requirements_.end()) {
            requirements = requirement_it->second;
        }
    }

    if (measurements.empty()) {
        result.meetsRequirements = false;
        result.violations.push_back("No measurements available");
        return result;
    }

    result.sampleSize = measurements.size();
    
    // Extract execution times
    std::vector<double> executionTimes;
    std::map<std::string, size_t> pathCounts;
    
    for (const auto& m : measurements) {
        executionTimes.push_back(m.executionTime);
        pathCounts[m.executionPath]++;
    }
    
    // Sort for percentile calculations
    std::sort(executionTimes.begin(), executionTimes.end());
    
    // Calculate statistics
    result.bcet = executionTimes.front();
    result.wcet = executionTimes.back();
    result.aet = std::accumulate(executionTimes.begin(), executionTimes.end(), 0.0) / executionTimes.size();
    
    // Calculate variance and standard deviation
    double variance = 0.0;
    for (double time : executionTimes) {
        variance += std::pow(time - result.aet, 2);
    }
    result.variance = variance / executionTimes.size();
    result.standardDeviation = std::sqrt(result.variance);
    
    // Calculate percentiles
    result.p50 = calculatePercentile(executionTimes, 0.50);
    result.p95 = calculatePercentile(executionTimes, 0.95);
    result.p99 = calculatePercentile(executionTimes, 0.99);
    result.p999 = calculatePercentile(executionTimes, 0.999);
    
    // Path analysis
    result.executionPaths = pathCounts.size();
    for (const auto& [path, count] : pathCounts) {
        // Find worst-case time for this path
        double worstTime = 0.0;
        for (const auto& m : measurements) {
            if (m.executionPath == path && m.executionTime > worstTime) {
                worstTime = m.executionTime;
            }
        }
        result.pathTimings[path] = worstTime;
    }
    
    // Find critical paths (top 3 worst-case paths)
    std::vector<std::pair<std::string, double>> sortedPaths(
        result.pathTimings.begin(), result.pathTimings.end());
    std::sort(sortedPaths.begin(), sortedPaths.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    
    for (size_t i = 0; i < std::min(size_t(3), sortedPaths.size()); ++i) {
        result.criticalPaths.push_back(sortedPaths[i].first);
    }
    
    // Calculate confidence
    result.confidence = 1.0 - (1.0 / std::sqrt(result.sampleSize));
    
    // Check requirements
    result.meetsRequirements = true;
    for (const auto& req : requirements) {
        bool met = true;
        double measured = 0.0;
        
        switch (req.type) {
            case TimingRequirementType::WORST_CASE_EXECUTION_TIME:
                measured = result.wcet;
                met = measured <= req.threshold;
                break;
            case TimingRequirementType::AVERAGE_EXECUTION_TIME:
                measured = result.aet;
                met = measured <= req.threshold;
                break;
            case TimingRequirementType::JITTER:
                measured = result.standardDeviation;
                met = measured <= req.threshold;
                break;
            default:
                break;
        }
        
        if (!met) {
            result.meetsRequirements = false;
            result.violations.push_back(req.requirementId + ": " + 
                                      std::to_string(measured) + "ms > " + 
                                      std::to_string(req.threshold) + "ms");
        }
    }
    
    {
        std::lock_guard<std::mutex> lock(dataMutex_);
        analysisResults_[functionName] = result;
    }
    return result;
}

TimingAnalysisTools::TimingAnalysisResult 
TimingAnalysisTools::performStaticAnalysis(const std::string& functionName) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    
    TimingAnalysisResult result;
    result.functionName = functionName;
    result.method = AnalysisMethod::STATIC_ANALYSIS;
    
    auto it = staticAnalyzers_.find(functionName);
    if (it != staticAnalyzers_.end()) {
        result.wcet = it->second.calculateWCET();
        result.criticalPaths = it->second.findCriticalPath();
        result.executionPaths = it->second.getBlockCount();
        
        // For static analysis, we use the WCET with safety margin
        result.wcet *= (1.0 + globalSafetyMargin_);
        result.confidence = 1.0; // Static analysis provides deterministic bounds
    }
    
    return result;
}

TimingAnalysisTools::TimingAnalysisResult 
TimingAnalysisTools::performHybridAnalysis(const std::string& functionName) {
    // Combine static and dynamic analysis
    auto staticResult = performStaticAnalysis(functionName);
    auto dynamicResult = performDynamicAnalysis(functionName);
    
    TimingAnalysisResult result;
    result.functionName = functionName;
    result.method = AnalysisMethod::HYBRID_ANALYSIS;
    
    // Use the more conservative WCET
    result.wcet = std::max(staticResult.wcet, dynamicResult.wcet);
    
    // Use dynamic measurements for other statistics
    result.bcet = dynamicResult.bcet;
    result.aet = dynamicResult.aet;
    result.standardDeviation = dynamicResult.standardDeviation;
    result.variance = dynamicResult.variance;
    result.p50 = dynamicResult.p50;
    result.p95 = dynamicResult.p95;
    result.p99 = dynamicResult.p99;
    result.p999 = dynamicResult.p999;
    
    // Combine path information
    result.executionPaths = std::max(staticResult.executionPaths, dynamicResult.executionPaths);
    result.pathTimings = dynamicResult.pathTimings;
    result.criticalPaths = staticResult.criticalPaths.empty() ? 
                          dynamicResult.criticalPaths : staticResult.criticalPaths;
    
    // Higher confidence due to cross-validation
    result.confidence = std::min(0.99, dynamicResult.confidence * 1.1);
    
    result.sampleSize = dynamicResult.sampleSize;
    result.meetsRequirements = dynamicResult.meetsRequirements;
    result.violations = dynamicResult.violations;
    
    return result;
}

TimingAnalysisTools::TimingAnalysisResult 
TimingAnalysisTools::performProbabilisticAnalysis(const std::string& functionName) {
    // Perform extreme value theory analysis for probabilistic WCET
    auto dynamicResult = performDynamicAnalysis(functionName);
    
    TimingAnalysisResult result = dynamicResult;
    result.method = AnalysisMethod::PROBABILISTIC;
    
    // Apply extreme value distribution to estimate probabilistic WCET
    // This is a simplified version - real implementation would use EVT
    double probabilisticFactor = 1.0 + (3.0 * result.standardDeviation / result.aet);
    result.wcet = result.p99 * probabilisticFactor;
    
    return result;
}

double TimingAnalysisTools::calculatePercentile(const std::vector<double>& sortedData, 
                                               double percentile) const {
    if (sortedData.empty()) return 0.0;
    
    size_t index = static_cast<size_t>(sortedData.size() * percentile);
    if (index >= sortedData.size()) index = sortedData.size() - 1;
    
    return sortedData[index];
}

void TimingAnalysisTools::checkDeadlines(const std::string& taskName, double executionTime) {
    auto it = deadlineAnalyses_.find(taskName);
    if (it != deadlineAnalyses_.end()) {
        auto& analysis = it->second;
        analysis.totalExecutions++;
        
        if (executionTime > analysis.deadline) {
            analysis.missedDeadlines++;
        }
        
        analysis.responseTime = std::max(analysis.responseTime, executionTime);
        analysis.slack = analysis.deadline - analysis.responseTime;
        analysis.utilizationFactor = analysis.responseTime / analysis.deadline;
        analysis.deadlineMissRate = static_cast<double>(analysis.missedDeadlines) / 
                                  analysis.totalExecutions;
    }
}

TimingAnalysisTools::SchedulabilityAnalysis 
TimingAnalysisTools::analyzeSchedulability(const std::vector<std::string>& taskNames) {
    SchedulabilityAnalysis analysis;
    analysis.schedulingPolicy = "Rate Monotonic"; // Example
    analysis.systemUtilization = 0.0;
    analysis.worstCaseResponseTime = 0.0;
    
    for (const auto& taskName : taskNames) {
        auto deadlineAnalysis = getDeadlineAnalysis(taskName);
        analysis.taskAnalyses.push_back(deadlineAnalysis);
        analysis.systemUtilization += deadlineAnalysis.utilizationFactor;
        analysis.worstCaseResponseTime = std::max(analysis.worstCaseResponseTime,
                                                  deadlineAnalysis.responseTime);
    }
    
    // Liu & Layland bound for Rate Monotonic
    size_t n = taskNames.size();
    double bound = n * (std::pow(2.0, 1.0/n) - 1.0);
    analysis.isSchedulable = analysis.systemUtilization <= bound;
    
    return analysis;
}

void TimingAnalysisTools::registerDeadline(const std::string& taskName, double deadlineMs) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    DeadlineAnalysis analysis;
    analysis.taskName = taskName;
    analysis.deadline = deadlineMs;
    analysis.responseTime = 0.0;
    analysis.slack = deadlineMs;
    analysis.utilizationFactor = 0.0;
    analysis.missedDeadlines = 0;
    analysis.totalExecutions = 0;
    analysis.deadlineMissRate = 0.0;
    
    deadlineAnalyses_[taskName] = analysis;
}

void TimingAnalysisTools::recordTaskExecution(const std::string& taskName, double executionTimeMs) {
    recordTiming(taskName, TimingMeasurement{
        std::chrono::high_resolution_clock::now(),
        executionTimeMs,
        executionTimeMs,
        0.0,
        0,
        0,
        ""
    });
}

TimingAnalysisTools::DeadlineAnalysis 
TimingAnalysisTools::getDeadlineAnalysis(const std::string& taskName) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    auto it = deadlineAnalyses_.find(taskName);
    if (it != deadlineAnalyses_.end()) {
        return it->second;
    }
    return DeadlineAnalysis{};
}

bool TimingAnalysisTools::verifyTimingRequirements(const std::string& functionName) const {
    auto result = analysisResults_.find(functionName);
    if (result != analysisResults_.end()) {
        return result->second.meetsRequirements;
    }
    return false;
}

std::vector<std::string> TimingAnalysisTools::getTimingViolations() const {
    std::vector<std::string> violations;
    for (const auto& [function, result] : analysisResults_) {
        if (!result.meetsRequirements) {
            violations.insert(violations.end(), result.violations.begin(), result.violations.end());
        }
    }
    return violations;
}

void TimingAnalysisTools::generateTimingReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        Logger::error("Failed to open timing report file: " + filename);
        return;
    }
    
    report << "=== Timing Analysis Report ===\n";
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n\n";
    
    for (const auto& [function, result] : analysisResults_) {
        report << "Function: " << function << "\n";
        report << "Analysis Method: ";
        switch (result.method) {
            case AnalysisMethod::STATIC_ANALYSIS:
                report << "Static Analysis\n";
                break;
            case AnalysisMethod::DYNAMIC_MEASUREMENT:
                report << "Dynamic Measurement\n";
                break;
            case AnalysisMethod::HYBRID_ANALYSIS:
                report << "Hybrid Analysis\n";
                break;
            case AnalysisMethod::PROBABILISTIC:
                report << "Probabilistic Analysis\n";
                break;
        }
        
        report << std::fixed << std::setprecision(3);
        report << "WCET: " << result.wcet << " ms\n";
        report << "BCET: " << result.bcet << " ms\n";
        report << "AET: " << result.aet << " ms\n";
        report << "Standard Deviation: " << result.standardDeviation << " ms\n";
        report << "P50: " << result.p50 << " ms\n";
        report << "P95: " << result.p95 << " ms\n";
        report << "P99: " << result.p99 << " ms\n";
        report << "P99.9: " << result.p999 << " ms\n";
        report << "Sample Size: " << result.sampleSize << "\n";
        report << "Execution Paths: " << result.executionPaths << "\n";
        report << "Confidence: " << (result.confidence * 100) << "%\n";
        report << "Meets Requirements: " << (result.meetsRequirements ? "YES" : "NO") << "\n";
        
        if (!result.violations.empty()) {
            report << "Violations:\n";
            for (const auto& violation : result.violations) {
                report << "  - " << violation << "\n";
            }
        }
        
        if (!result.criticalPaths.empty()) {
            report << "Critical Paths:\n";
            for (const auto& path : result.criticalPaths) {
                report << "  - " << path << "\n";
            }
        }
        
        report << "\n" << std::string(50, '-') << "\n\n";
    }
    
    report.close();
    Logger::info("Timing report generated: " + filename);
}

void TimingAnalysisTools::generateWCETReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        Logger::error("Failed to open WCET report file: " + filename);
        return;
    }
    
    report << "=== WCET Analysis Report ===\n";
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n\n";
    
    report << std::fixed << std::setprecision(3);
    report << "Function,WCET_ms,Method,Confidence,Paths,Critical_Path\n";
    
    for (const auto& [function, result] : analysisResults_) {
        report << function << ","
               << result.wcet << ","
               << static_cast<int>(result.method) << ","
               << result.confidence << ","
               << result.executionPaths << ",";
        
        if (!result.criticalPaths.empty()) {
            report << result.criticalPaths[0];
        }
        report << "\n";
    }
    
    report.close();
    Logger::info("WCET report generated: " + filename);
}

void TimingAnalysisTools::exportTimingData(const std::string& filename) const {
    std::ofstream output(filename);
    if (!output.is_open()) {
        Logger::error("Failed to open timing data export file: " + filename);
        return;
    }

    const auto quote = [](const std::string& value) {
        std::string escaped = "\"";
        for (const char character : value) {
            if (character == '"') {
                escaped.push_back('"');
            }
            escaped.push_back(character);
        }
        escaped.push_back('"');
        return escaped;
    };

    output << "function,timestamp_ns,execution_time_ms,cpu_time_ms,wait_time_ms,"
              "context_switches,cache_stats,execution_path\n";
    std::lock_guard<std::mutex> lock(dataMutex_);
    for (const auto& [function_name, measurements] : measurements_) {
        for (const auto& measurement : measurements) {
            const auto timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                measurement.timestamp.time_since_epoch()).count();
            output << quote(function_name) << ','
                   << timestamp_ns << ','
                   << measurement.executionTime << ','
                   << measurement.cpuTime << ','
                   << measurement.waitTime << ','
                   << measurement.contextSwitches << ','
                   << measurement.cacheStats << ','
                   << quote(measurement.executionPath) << '\n';
        }
    }

    if (!output.good()) {
        Logger::error("Failed while writing timing data export file: " + filename);
        return;
    }
    Logger::info("Timing data exported: " + filename);
}

void TimingAnalysisTools::enableDeadlineMonitoring(bool enable) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    deadlineMonitoringEnabled_ = enable;
}

void TimingAnalysisTools::setDeadlineMissCallback(
    std::function<void(const std::string&, double)> callback) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    deadlineMissCallback_ = callback;
}

void TimingAnalysisTools::setConfidenceLevel(double confidence) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    confidenceLevel_ = confidence;
}

void TimingAnalysisTools::setSafetyMargin(double margin) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    globalSafetyMargin_ = margin;
}

// AutopilotTimingAnalysis implementation
AutopilotTimingAnalysis::FCCTimingBreakdown AutopilotTimingAnalysis::analyzeFCCTiming() {
    FCCTimingBreakdown breakdown;
    
    // Example timing breakdown (would be measured in real implementation)
    breakdown.sensorReadTime = 2.5;              // 2.5ms
    breakdown.dataValidationTime = 1.5;          // 1.5ms
    breakdown.controlLawComputationTime = 8.0;   // 8.0ms
    breakdown.actuatorCommandTime = 2.0;         // 2.0ms
    breakdown.healthMonitoringTime = 1.0;        // 1.0ms
    breakdown.totalCycleTime = 15.0;             // 15.0ms total
    
    return breakdown;
}

AutopilotTimingAnalysis::AFDTimingBreakdown AutopilotTimingAnalysis::analyzeAFDTiming() {
    AFDTimingBreakdown breakdown;
    
    breakdown.modeLogicTime = 50.0;              // 50ms
    breakdown.transitionValidationTime = 100.0;   // 100ms
    breakdown.commandGenerationTime = 30.0;       // 30ms
    breakdown.annunciationTime = 20.0;           // 20ms
    breakdown.totalProcessingTime = 200.0;        // 200ms total
    
    return breakdown;
}

AutopilotTimingAnalysis::SensorFusionTimingBreakdown 
AutopilotTimingAnalysis::analyzeSensorFusionTiming() {
    SensorFusionTimingBreakdown breakdown;
    
    breakdown.dataAcquisitionTime = 5.0;         // 5ms
    breakdown.filteringTime = 10.0;              // 10ms
    breakdown.fusionAlgorithmTime = 15.0;        // 15ms
    breakdown.validationTime = 5.0;              // 5ms
    breakdown.totalFusionTime = 35.0;            // 35ms total
    
    return breakdown;
}

std::vector<TimingAnalysisTools::TimingRequirement> 
AutopilotTimingAnalysis::getDO178CTimingRequirements() {
    return {
        // FCC Requirements
        {"FCC-TIME-001", "FCC_ProcessCycle", TimingAnalysisTools::TimingRequirementType::WORST_CASE_EXECUTION_TIME,
         20.0, 0.1, DesignAssuranceLevel::DAL_A, "FCC cycle time shall not exceed 20ms"},
        
        {"FCC-TIME-002", "FCC_ProcessCycle", TimingAnalysisTools::TimingRequirementType::AVERAGE_EXECUTION_TIME,
         15.0, 0.1, DesignAssuranceLevel::DAL_A, "FCC average cycle time shall be under 15ms"},
        
        {"FCC-TIME-003", "FCC_ProcessCycle", TimingAnalysisTools::TimingRequirementType::JITTER,
         2.0, 0.1, DesignAssuranceLevel::DAL_A, "FCC timing jitter shall not exceed 2ms"},
        
        // AFD Requirements
        {"AFD-TIME-001", "AFD_ModeTransition", TimingAnalysisTools::TimingRequirementType::WORST_CASE_EXECUTION_TIME,
         1000.0, 0.1, DesignAssuranceLevel::DAL_B, "Mode transitions shall complete within 1s"},
        
        {"AFD-TIME-002", "AFD_PilotOverride", TimingAnalysisTools::TimingRequirementType::RESPONSE_TIME,
         100.0, 0.1, DesignAssuranceLevel::DAL_A, "Pilot override response within 100ms"},
        
        // Sensor Requirements
        {"SENS-TIME-001", "Sensor_DataFusion", TimingAnalysisTools::TimingRequirementType::WORST_CASE_EXECUTION_TIME,
         50.0, 0.1, DesignAssuranceLevel::DAL_A, "Sensor fusion shall complete within 50ms"},
        
        // FEP Requirements
        {"FEP-TIME-001", "FEP_Intervention", TimingAnalysisTools::TimingRequirementType::RESPONSE_TIME,
         200.0, 0.1, DesignAssuranceLevel::DAL_A, "FEP intervention within 200ms"},
        
        // Stall Protection Requirements
        {"SPS-TIME-001", "SPS_StickPusher", TimingAnalysisTools::TimingRequirementType::RESPONSE_TIME,
         1000.0, 0.1, DesignAssuranceLevel::DAL_A, "Stick pusher activation within 1s"}
    };
}

void AutopilotTimingAnalysis::runTimingTestSuite(const std::string& outputFile) {
    auto& timingTools = TimingAnalysisTools::getInstance();
    
    // Register all DO-178C timing requirements
    auto requirements = getDO178CTimingRequirements();
    for (const auto& req : requirements) {
        timingTools.registerTimingRequirement(req);
    }
    
    // Run timing analyses for all components
    timingTools.analyzeFunction("FCC_ProcessCycle", TimingAnalysisTools::AnalysisMethod::HYBRID_ANALYSIS);
    timingTools.analyzeFunction("AFD_ModeTransition", TimingAnalysisTools::AnalysisMethod::DYNAMIC_MEASUREMENT);
    timingTools.analyzeFunction("AFD_PilotOverride", TimingAnalysisTools::AnalysisMethod::DYNAMIC_MEASUREMENT);
    timingTools.analyzeFunction("Sensor_DataFusion", TimingAnalysisTools::AnalysisMethod::HYBRID_ANALYSIS);
    timingTools.analyzeFunction("FEP_Intervention", TimingAnalysisTools::AnalysisMethod::DYNAMIC_MEASUREMENT);
    timingTools.analyzeFunction("SPS_StickPusher", TimingAnalysisTools::AnalysisMethod::DYNAMIC_MEASUREMENT);
    
    // Generate comprehensive timing report
    timingTools.generateTimingReport(outputFile);
}
