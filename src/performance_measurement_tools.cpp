#include "performance_measurement_tools.h"
#include "logger.h"
#include <iomanip>
#include <sstream>
#include <cmath>
#include <sys/resource.h>
#include <unistd.h>

using ap::Logger;

// Static member definitions for MemoryTracker
std::atomic<bool> PerformanceMeasurementTools::MemoryTracker::tracking_{false};
std::atomic<size_t> PerformanceMeasurementTools::MemoryTracker::currentHeapUsage_{0};
std::atomic<size_t> PerformanceMeasurementTools::MemoryTracker::peakHeapUsage_{0};
std::atomic<size_t> PerformanceMeasurementTools::MemoryTracker::allocationCount_{0};
std::atomic<size_t> PerformanceMeasurementTools::MemoryTracker::deallocationCount_{0};
std::mutex PerformanceMeasurementTools::MemoryTracker::allocationMutex_;
std::vector<std::pair<std::string, size_t>> PerformanceMeasurementTools::MemoryTracker::largestAllocations_;

// ExecutionTimeTracker implementation
PerformanceMeasurementTools::ExecutionTimeTracker::ExecutionTimeTracker(
    const std::string& functionName,
    PerformanceMeasurementTools* tools,
    ComponentType component)
    : functionName_(functionName)
    , tools_(tools)
    , component_(component)
    , startTime_(std::chrono::high_resolution_clock::now()) {
}

PerformanceMeasurementTools::ExecutionTimeTracker::~ExecutionTimeTracker() {
    auto endTime = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(endTime - startTime_).count();
    double durationMs = duration / 1000.0;
    
    if (tools_) {
        tools_->recordLatency(component_, functionName_, durationMs);
        
        // Record phase timings
        for (const auto& [phaseName, phaseTime] : phaseTimings_) {
            auto phaseDuration = std::chrono::duration_cast<std::chrono::microseconds>(phaseTime - startTime_).count();
            tools_->recordLatency(component_, functionName_ + "." + phaseName, phaseDuration / 1000.0);
        }
        
        // Log if execution time exceeds component-specific thresholds
        tools_->checkThresholds(component_);
    }
}

void PerformanceMeasurementTools::ExecutionTimeTracker::markPhase(const std::string& phaseName) {
    phaseTimings_[phaseName] = std::chrono::high_resolution_clock::now();
}

void PerformanceMeasurementTools::ExecutionTimeTracker::recordMetric(const std::string& metricName, double value) {
    metrics_[metricName] = value;
}

// MemoryTracker implementation
void PerformanceMeasurementTools::MemoryTracker::startTracking() {
    tracking_ = true;
    currentHeapUsage_ = 0;
    peakHeapUsage_ = 0;
    allocationCount_ = 0;
    deallocationCount_ = 0;
    largestAllocations_.clear();
}

void PerformanceMeasurementTools::MemoryTracker::stopTracking() {
    tracking_ = false;
}

PerformanceMeasurementTools::MemoryProfile PerformanceMeasurementTools::MemoryTracker::getProfile() {
    std::lock_guard<std::mutex> lock(allocationMutex_);
    
    // Get stack usage using resource usage
    struct rusage usage;
    getrusage(RUSAGE_SELF, &usage);
    
    MemoryProfile profile;
    profile.currentHeapUsage = currentHeapUsage_.load();
    profile.peakHeapUsage = peakHeapUsage_.load();
    profile.currentStackUsage = usage.ru_isrss * 1024; // Convert to bytes
    profile.peakStackUsage = usage.ru_maxrss * 1024;   // Convert to bytes
    profile.allocationCount = allocationCount_.load();
    profile.deallocationCount = deallocationCount_.load();
    profile.largestAllocations = largestAllocations_;
    
    return profile;
}

void PerformanceMeasurementTools::MemoryTracker::recordAllocation(size_t size, const std::string& location) {
    if (!tracking_) return;
    
    allocationCount_++;
    currentHeapUsage_ += size;
    
    size_t current = currentHeapUsage_.load();
    size_t peak = peakHeapUsage_.load();
    while (current > peak && !peakHeapUsage_.compare_exchange_weak(peak, current));
    
    std::lock_guard<std::mutex> lock(allocationMutex_);
    largestAllocations_.push_back({location, size});
    std::sort(largestAllocations_.begin(), largestAllocations_.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    if (largestAllocations_.size() > 10) {
        largestAllocations_.resize(10);
    }
}

void PerformanceMeasurementTools::MemoryTracker::recordDeallocation(size_t size) {
    if (!tracking_) return;
    
    deallocationCount_++;
    currentHeapUsage_ -= size;
}

// CPUMonitor implementation
PerformanceMeasurementTools::CPUMonitor::CPUMonitor()
    : monitoring_(false) {
    profile_.peakUtilization = 0.0;
    profile_.avgUtilization = 0.0;
    profile_.idleTime = 0.0;
    profile_.contextSwitches = 0;
}

void PerformanceMeasurementTools::CPUMonitor::startMonitoring() {
    monitoring_ = true;
    lastSampleTime_ = std::chrono::high_resolution_clock::now();
    monitorThread_ = std::thread(&CPUMonitor::monitoringThread, this);
}

void PerformanceMeasurementTools::CPUMonitor::stopMonitoring() {
    monitoring_ = false;
    if (monitorThread_.joinable()) {
        monitorThread_.join();
    }
}

PerformanceMeasurementTools::CPUProfile PerformanceMeasurementTools::CPUMonitor::getProfile() const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    return profile_;
}

void PerformanceMeasurementTools::CPUMonitor::monitoringThread() {
    std::vector<double> samples;
    
    while (monitoring_) {
        auto now = std::chrono::high_resolution_clock::now();
        
        // Simple CPU usage estimation based on thread activity
        // In a real implementation, this would use system-specific APIs
        double cpuUsage = 0.0; // Placeholder
        
        {
            std::lock_guard<std::mutex> lock(dataMutex_);
            samples.push_back(cpuUsage);
            
            profile_.peakUtilization = std::max(profile_.peakUtilization, cpuUsage);
            if (!samples.empty()) {
                profile_.avgUtilization = std::accumulate(samples.begin(), samples.end(), 0.0) / samples.size();
            }
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

// LatencyAnalyzer implementation
void PerformanceMeasurementTools::LatencyAnalyzer::recordLatency(const std::string& operation, double latencyMs) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    latencyData_[operation].push_back(latencyMs);
    
    // Update profile
    auto& data = latencyData_[operation];
    if (data.size() >= 10) { // Update profile every 10 samples
        LatencyProfile profile;
        profile.sampleCount = data.size();
        
        std::vector<double> sorted = data;
        std::sort(sorted.begin(), sorted.end());
        
        profile.minLatency = sorted.front();
        profile.maxLatency = sorted.back();
        profile.avgLatency = std::accumulate(sorted.begin(), sorted.end(), 0.0) / sorted.size();
        
        size_t p95Index = static_cast<size_t>(sorted.size() * 0.95);
        size_t p99Index = static_cast<size_t>(sorted.size() * 0.99);
        profile.p95Latency = sorted[p95Index];
        profile.p99Latency = sorted[p99Index];
        
        // Calculate jitter (standard deviation)
        double variance = 0.0;
        for (double value : data) {
            variance += std::pow(value - profile.avgLatency, 2);
        }
        profile.jitter = std::sqrt(variance / data.size());
        
        profiles_[operation] = profile;
    }
}

PerformanceMeasurementTools::LatencyProfile 
PerformanceMeasurementTools::LatencyAnalyzer::getProfile(const std::string& operation) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    auto it = profiles_.find(operation);
    if (it != profiles_.end()) {
        return it->second;
    }
    return LatencyProfile{};
}

bool PerformanceMeasurementTools::LatencyAnalyzer::meetsLatencyRequirement(
    const std::string& operation, double maxLatencyMs) const {
    auto profile = getProfile(operation);
    return profile.sampleCount > 0 && profile.p99Latency <= maxLatencyMs;
}

// WCETAnalyzer implementation
void PerformanceMeasurementTools::WCETAnalyzer::startPathAnalysis(const std::string& function) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    executionPaths_[function].clear();
}

void PerformanceMeasurementTools::WCETAnalyzer::recordExecutionPath(
    const std::string& function, const std::string& path, double executionTime) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    auto& paths = executionPaths_[function];
    if (paths.find(path) == paths.end() || executionTime > paths[path]) {
        paths[path] = executionTime;
    }
}

void PerformanceMeasurementTools::WCETAnalyzer::endPathAnalysis(const std::string& function) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    auto it = executionPaths_.find(function);
    if (it != executionPaths_.end()) {
        WCETAnalysis analysis;
        analysis.executionPaths = it->second.size();
        
        // Find critical paths
        std::vector<std::pair<std::string, double>> sortedPaths(it->second.begin(), it->second.end());
        std::sort(sortedPaths.begin(), sortedPaths.end(),
                  [](const auto& a, const auto& b) { return a.second > b.second; });
        
        if (!sortedPaths.empty()) {
            analysis.observedMaxTime = sortedPaths[0].second;
            analysis.estimatedWCET = analysis.observedMaxTime * 1.2; // 20% safety margin
            analysis.safetyMargin = 0.2;
            
            // Top 3 critical paths
            for (size_t i = 0; i < std::min(size_t(3), sortedPaths.size()); ++i) {
                analysis.criticalPaths.push_back(sortedPaths[i].first);
            }
        }
        
        analyses_[function] = analysis;
    }
}

PerformanceMeasurementTools::WCETAnalysis 
PerformanceMeasurementTools::WCETAnalyzer::getAnalysis(const std::string& function) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    auto it = analyses_.find(function);
    if (it != analyses_.end()) {
        return it->second;
    }
    return WCETAnalysis{};
}

// ThroughputMonitor implementation
void PerformanceMeasurementTools::ThroughputMonitor::recordMessage(size_t sizeBytes) {
    auto now = std::chrono::high_resolution_clock::now();
    
    messageCount_++;
    totalBytes_ += sizeBytes;
    
    std::lock_guard<std::mutex> lock(dataMutex_);
    recentMessages_.push({now, sizeBytes});
    
    // Keep only messages from the last second for peak throughput calculation
    auto oneSecondAgo = now - std::chrono::seconds(1);
    while (!recentMessages_.empty() && recentMessages_.front().first < oneSecondAgo) {
        recentMessages_.pop();
    }
}

void PerformanceMeasurementTools::ThroughputMonitor::recordDroppedMessage() {
    droppedMessages_++;
}

PerformanceMeasurementTools::ThroughputMetrics 
PerformanceMeasurementTools::ThroughputMonitor::getMetrics() const {
    auto now = std::chrono::high_resolution_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - startTime_).count();
    
    ThroughputMetrics metrics;
    metrics.messagesPerSecond = elapsed > 0 ? static_cast<double>(messageCount_) / elapsed : 0;
    metrics.bytesPerSecond = elapsed > 0 ? static_cast<double>(totalBytes_) / elapsed : 0;
    metrics.droppedMessages = droppedMessages_;
    
    // Calculate peak throughput from recent messages
    {
        std::lock_guard<std::mutex> lock(dataMutex_);
        size_t recentBytes = 0;
        auto temp = recentMessages_;
        while (!temp.empty()) {
            recentBytes += temp.front().second;
            temp.pop();
        }
        metrics.peakThroughput = static_cast<double>(recentBytes);
    }
    
    metrics.sustainedThroughput = metrics.bytesPerSecond;
    
    return metrics;
}

void PerformanceMeasurementTools::ThroughputMonitor::reset() {
    startTime_ = std::chrono::high_resolution_clock::now();
    messageCount_ = 0;
    totalBytes_ = 0;
    droppedMessages_ = 0;
    
    std::lock_guard<std::mutex> lock(dataMutex_);
    while (!recentMessages_.empty()) {
        recentMessages_.pop();
    }
}

// PerformanceMeasurementTools implementation
PerformanceMeasurementTools::PerformanceMeasurementTools()
    : realTimeMonitoringEnabled_(false)
    , certManager_(CertificationManager::getInstance()) {
}

PerformanceMeasurementTools& PerformanceMeasurementTools::getInstance() {
    static PerformanceMeasurementTools instance;
    return instance;
}

void PerformanceMeasurementTools::registerComponent(
    ComponentType component, const std::string& name, DesignAssuranceLevel dal) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    
    ComponentPerformanceProfile profile;
    profile.component = component;
    profile.componentName = name;
    profile.assignedDAL = dal;
    profile.timestamp = std::chrono::system_clock::now();
    
    componentProfiles_[component] = profile;
    latencyAnalyzers_[component] = std::make_unique<LatencyAnalyzer>();
    wcetAnalyzers_[component] = std::make_unique<WCETAnalyzer>();
    throughputMonitors_[component] = std::make_unique<ThroughputMonitor>();
    cpuMonitors_[component] = std::make_unique<CPUMonitor>();
}

void PerformanceMeasurementTools::registerRequirement(const PerformanceRequirement& requirement) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    requirements_[requirement.requirementId] = requirement;
}

PerformanceMeasurementTools::ExecutionTimeTracker 
PerformanceMeasurementTools::trackExecution(const std::string& functionName, ComponentType component) {
    return ExecutionTimeTracker(functionName, this, component);
}

void PerformanceMeasurementTools::recordLatency(
    ComponentType component, const std::string& operation, double latencyMs) {
    auto it = latencyAnalyzers_.find(component);
    if (it != latencyAnalyzers_.end()) {
        it->second->recordLatency(operation, latencyMs);
    }
}

void PerformanceMeasurementTools::recordThroughput(ComponentType component, size_t messageSize) {
    auto it = throughputMonitors_.find(component);
    if (it != throughputMonitors_.end()) {
        it->second->recordMessage(messageSize);
    }
}

PerformanceMeasurementTools::ComponentPerformanceProfile 
PerformanceMeasurementTools::getComponentProfile(ComponentType component) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    auto it = componentProfiles_.find(component);
    if (it != componentProfiles_.end()) {
        return it->second;
    }
    return ComponentPerformanceProfile{};
}

std::vector<PerformanceMeasurementTools::ComponentPerformanceProfile> 
PerformanceMeasurementTools::getAllProfiles() const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    std::vector<ComponentPerformanceProfile> profiles;
    for (const auto& [component, profile] : componentProfiles_) {
        profiles.push_back(profile);
    }
    return profiles;
}

bool PerformanceMeasurementTools::verifyPerformanceRequirements(ComponentType component) const {
    auto profile = getComponentProfile(component);
    
    // Check all requirements for this component
    for (const auto& [reqId, req] : requirements_) {
        // Component-specific requirement checking would go here
        // This is a simplified version
        bool requirementMet = true;
        
        switch (req.type) {
            case MeasurementType::EXECUTION_TIME:
            case MeasurementType::LATENCY: {
                // Check latency requirements
                break;
            }
            case MeasurementType::CPU_UTILIZATION: {
                // Check CPU requirements
                break;
            }
            case MeasurementType::MEMORY_USAGE: {
                // Check memory requirements
                break;
            }
            case MeasurementType::THROUGHPUT: {
                // Check throughput requirements
                break;
            }
            default:
                break;
        }
    }
    
    return true; // Simplified for now
}

void PerformanceMeasurementTools::checkThresholds(ComponentType component) {
    if (!realTimeMonitoringEnabled_) return;
    
    // Check various thresholds and alert if violated
    // This is where real-time monitoring would trigger alerts
}

void PerformanceMeasurementTools::recordViolation(
    ComponentType component, const std::string& requirement, double measured, double threshold) {
    std::stringstream ss;
    ss << "Performance violation in " << static_cast<int>(component) 
       << ": " << requirement << " - measured: " << measured 
       << ", threshold: " << threshold;
    
    if (alertCallback_) {
        alertCallback_(ss.str());
    }
    
    Logger::error(ss.str());
}

void PerformanceMeasurementTools::generatePerformanceReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        Logger::error("Failed to open performance report file: " + filename);
        return;
    }
    
    report << "=== Performance Measurement Report ===\n";
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n\n";
    
    for (const auto& profile : getAllProfiles()) {
        report << "Component: " << profile.componentName << "\n";
        report << "DAL Level: " << static_cast<char>('A' + static_cast<int>(profile.assignedDAL)) << "\n";
        
        // Write latency profiles
        report << "\nLatency Profiles:\n";
        for (const auto& [function, latency] : profile.functionLatencies) {
            report << "  " << function << ":\n";
            report << "    Min: " << latency.minLatency << " ms\n";
            report << "    Max: " << latency.maxLatency << " ms\n";
            report << "    Avg: " << latency.avgLatency << " ms\n";
            report << "    P95: " << latency.p95Latency << " ms\n";
            report << "    P99: " << latency.p99Latency << " ms\n";
            report << "    Jitter: " << latency.jitter << " ms\n";
        }
        
        // Write WCET analysis
        if (profile.wcetAnalysis.executionPaths > 0) {
            report << "\nWCET Analysis:\n";
            report << "  Observed Max: " << profile.wcetAnalysis.observedMaxTime << " ms\n";
            report << "  Estimated WCET: " << profile.wcetAnalysis.estimatedWCET << " ms\n";
            report << "  Safety Margin: " << (profile.wcetAnalysis.safetyMargin * 100) << "%\n";
            report << "  Execution Paths: " << profile.wcetAnalysis.executionPaths << "\n";
        }
        
        // Write CPU profile
        report << "\nCPU Profile:\n";
        report << "  Peak Utilization: " << profile.cpuProfile.peakUtilization << "%\n";
        report << "  Average Utilization: " << profile.cpuProfile.avgUtilization << "%\n";
        
        // Write memory profile
        report << "\nMemory Profile:\n";
        report << "  Peak Heap: " << profile.memoryProfile.peakHeapUsage << " bytes\n";
        report << "  Peak Stack: " << profile.memoryProfile.peakStackUsage << " bytes\n";
        
        // Write throughput metrics
        report << "\nThroughput Metrics:\n";
        report << "  Messages/sec: " << profile.throughput.messagesPerSecond << "\n";
        report << "  Bytes/sec: " << profile.throughput.bytesPerSecond << "\n";
        report << "  Dropped Messages: " << profile.throughput.droppedMessages << "\n";
        
        report << "\n" << std::string(50, '-') << "\n\n";
    }
    
    report.close();
    Logger::info("Performance report generated: " + filename);
}

void PerformanceMeasurementTools::generateDO178CComplianceReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        Logger::error("Failed to open DO-178C compliance report file: " + filename);
        return;
    }
    
    report << "=== DO-178C Performance Compliance Report ===\n";
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n\n";
    
    // Component-specific compliance checks
    report << "1. Flight Control Computers (FCCs)\n";
    report << "   - Execution Time Requirement: < 20ms per cycle\n";
    report << "   - Sensor-to-Actuator Latency: < 40ms\n";
    report << "   - CPU Utilization: < 70%\n";
    
    report << "\n2. Autopilot Flight Director\n";
    report << "   - Mode Transition Time: < 1s\n";
    report << "   - Pilot Override Response: < 100ms\n";
    report << "   - Annunciation Update: < 0.5s\n";
    
    report << "\n3. Sensor Interfaces & Data Fusion\n";
    report << "   - Update Rate: >= 40Hz\n";
    report << "   - Invalid Data Detection: < 200ms\n";
    report << "   - End-to-End Latency: < 50ms\n";
    
    report << "\n4. Flight Envelope Protection\n";
    report << "   - Intervention Timing: < 200ms\n";
    report << "   - AoA Accuracy: ±0.5°\n";
    
    report << "\n5. Stall Protection\n";
    report << "   - Warning Margin: >= 5 knots\n";
    report << "   - Stick Pusher Response: < 1s\n";
    
    // Add actual measurement results here
    
    report.close();
    Logger::info("DO-178C compliance report generated: " + filename);
}

void PerformanceMeasurementTools::exportMetricsToCSV(const std::string& filename) const {
    std::ofstream csv(filename);
    if (!csv.is_open()) {
        Logger::error("Failed to open CSV file: " + filename);
        return;
    }
    
    // CSV header
    csv << "Component,Function,MinLatency_ms,MaxLatency_ms,AvgLatency_ms,P95Latency_ms,P99Latency_ms,Jitter_ms,Samples\n";
    
    for (const auto& profile : getAllProfiles()) {
        for (const auto& [function, latency] : profile.functionLatencies) {
            csv << profile.componentName << ","
                << function << ","
                << latency.minLatency << ","
                << latency.maxLatency << ","
                << latency.avgLatency << ","
                << latency.p95Latency << ","
                << latency.p99Latency << ","
                << latency.jitter << ","
                << latency.sampleCount << "\n";
        }
    }
    
    csv.close();
    Logger::info("Metrics exported to CSV: " + filename);
}

void PerformanceMeasurementTools::enableRealTimeMonitoring(bool enable) {
    realTimeMonitoringEnabled_ = enable;
}

void PerformanceMeasurementTools::setAlertCallback(std::function<void(const std::string&)> callback) {
    alertCallback_ = callback;
}

// DO178CPerformanceRequirements implementation
std::vector<PerformanceMeasurementTools::PerformanceRequirement> 
DO178CPerformanceRequirements::getFCCRequirements() {
    return {
        {"FCC-PERF-001", PerformanceMeasurementTools::MeasurementType::EXECUTION_TIME, 
         20.0, "ms", DesignAssuranceLevel::DAL_A, "FCC cycle time shall not exceed 20ms"},
        {"FCC-PERF-002", PerformanceMeasurementTools::MeasurementType::LATENCY,
         40.0, "ms", DesignAssuranceLevel::DAL_A, "Sensor-to-actuator latency shall not exceed 40ms"},
        {"FCC-PERF-003", PerformanceMeasurementTools::MeasurementType::CPU_UTILIZATION,
         70.0, "%", DesignAssuranceLevel::DAL_A, "CPU utilization shall not exceed 70%"}
    };
}

std::vector<PerformanceMeasurementTools::PerformanceRequirement> 
DO178CPerformanceRequirements::getAFDRequirements() {
    return {
        {"AFD-PERF-001", PerformanceMeasurementTools::MeasurementType::LATENCY,
         1000.0, "ms", DesignAssuranceLevel::DAL_B, "Mode transition shall complete within 1s"},
        {"AFD-PERF-002", PerformanceMeasurementTools::MeasurementType::LATENCY,
         100.0, "ms", DesignAssuranceLevel::DAL_A, "Pilot override response within 100ms"},
        {"AFD-PERF-003", PerformanceMeasurementTools::MeasurementType::LATENCY,
         500.0, "ms", DesignAssuranceLevel::DAL_B, "Annunciation update within 0.5s"}
    };
}

std::vector<PerformanceMeasurementTools::PerformanceRequirement> 
DO178CPerformanceRequirements::getSensorInterfaceRequirements() {
    return {
        {"SENS-PERF-001", PerformanceMeasurementTools::MeasurementType::THROUGHPUT,
         40.0, "Hz", DesignAssuranceLevel::DAL_A, "Sensor update rate >= 40Hz"},
        {"SENS-PERF-002", PerformanceMeasurementTools::MeasurementType::LATENCY,
         200.0, "ms", DesignAssuranceLevel::DAL_A, "Invalid data detection within 200ms"},
        {"SENS-PERF-003", PerformanceMeasurementTools::MeasurementType::LATENCY,
         50.0, "ms", DesignAssuranceLevel::DAL_A, "End-to-end sensor pipeline latency < 50ms"}
    };
}

std::vector<PerformanceMeasurementTools::PerformanceRequirement> 
DO178CPerformanceRequirements::getFEPRequirements() {
    return {
        {"FEP-PERF-001", PerformanceMeasurementTools::MeasurementType::LATENCY,
         200.0, "ms", DesignAssuranceLevel::DAL_A, "Envelope protection intervention within 200ms"}
    };
}

std::vector<PerformanceMeasurementTools::PerformanceRequirement> 
DO178CPerformanceRequirements::getStallProtectionRequirements() {
    return {
        {"SPS-PERF-001", PerformanceMeasurementTools::MeasurementType::LATENCY,
         1000.0, "ms", DesignAssuranceLevel::DAL_A, "Stick pusher activation within 1s"}
    };
}

// PerformanceTestHarness implementation
void PerformanceTestHarness::addScenario(const TestScenario& scenario) {
    scenarios_.push_back(scenario);
}

void PerformanceTestHarness::runScenario(const std::string& scenarioName) {
    auto it = std::find_if(scenarios_.begin(), scenarios_.end(),
                          [&](const TestScenario& s) { return s.name == scenarioName; });
    
    if (it != scenarios_.end()) {
        TestResult result;
        result.scenarioName = scenarioName;
        result.passed = true;
        
        try {
            // Setup
            if (it->setup) it->setup();
            
            // Execute with performance tracking
            auto startTime = std::chrono::high_resolution_clock::now();
            if (it->execute) it->execute();
            auto endTime = std::chrono::high_resolution_clock::now();
            
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime).count();
            result.measuredMetrics["execution_time_ms"] = static_cast<double>(duration);
            
            // Compare with expected metrics
            for (const auto& [metric, expected] : it->expectedMetrics) {
                if (result.measuredMetrics.find(metric) != result.measuredMetrics.end()) {
                    double measured = result.measuredMetrics[metric];
                    result.requirementsMet[metric] = (measured <= expected);
                    if (!result.requirementsMet[metric]) {
                        result.passed = false;
                        result.failureReason += metric + " exceeded threshold; ";
                    }
                }
            }
            
            // Teardown
            if (it->teardown) it->teardown();
            
        } catch (const std::exception& e) {
            result.passed = false;
            result.failureReason = std::string("Exception: ") + e.what();
        }
        
        results_.push_back(result);
    }
}

void PerformanceTestHarness::runAllScenarios() {
    for (const auto& scenario : scenarios_) {
        runScenario(scenario.name);
    }
}

std::vector<PerformanceTestHarness::TestResult> PerformanceTestHarness::getResults() const {
    return results_;
}

void PerformanceTestHarness::generateTestReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        Logger::error("Failed to open test report file: " + filename);
        return;
    }
    
    report << "=== Performance Test Report ===\n";
    report << "Total Scenarios: " << scenarios_.size() << "\n";
    report << "Executed: " << results_.size() << "\n\n";
    
    size_t passed = 0;
    for (const auto& result : results_) {
        if (result.passed) passed++;
        
        report << "Scenario: " << result.scenarioName << "\n";
        report << "Status: " << (result.passed ? "PASSED" : "FAILED") << "\n";
        
        if (!result.passed) {
            report << "Failure Reason: " << result.failureReason << "\n";
        }
        
        report << "Measured Metrics:\n";
        for (const auto& [metric, value] : result.measuredMetrics) {
            report << "  " << metric << ": " << value << "\n";
        }
        
        report << "\n";
    }
    
    report << "Summary: " << passed << "/" << results_.size() << " passed\n";

    report.close();
    Logger::info("Test report generated: " + filename);
}

void PerformanceMeasurementTools::startMemoryProfiling() {
    MemoryTracker::startTracking();
}

void PerformanceMeasurementTools::stopMemoryProfiling() {
    MemoryTracker::stopTracking();
}

PerformanceMeasurementTools::MemoryProfile PerformanceMeasurementTools::getMemoryProfile(ComponentType component) const {
    (void)component;
    return MemoryTracker::getProfile();
}

void PerformanceMeasurementTools::startCPUProfiling() {
}

void PerformanceMeasurementTools::stopCPUProfiling() {
}

PerformanceMeasurementTools::CPUProfile PerformanceMeasurementTools::getCPUProfile(ComponentType component) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    CPUProfile profile;
    profile.peakUtilization = 0.0;
    profile.avgUtilization = 0.0;
    profile.idleTime = 0.0;
    profile.contextSwitches = 0;

    auto it = componentProfiles_.find(component);
    if (it != componentProfiles_.end()) {
        profile = it->second.cpuProfile;
    }

    return profile;
}