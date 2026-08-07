#pragma once

#include <chrono>
#include <vector>
#include <map>
#include <string>
#include <mutex>
#include <memory>
#include <functional>
#include <atomic>
#include <thread>
#include <fstream>
#include <algorithm>
#include <numeric>
#include <queue>
#include <unordered_map>
#include "certification.h"
#include "performance_metrics.h"
#include "ap_types.h"

using ap::DesignAssuranceLevel;
using ap::certification::CertificationManager;

class PerformanceMeasurementTools {
public:
    enum class MeasurementType {
        EXECUTION_TIME,
        LATENCY,
        CPU_UTILIZATION,
        MEMORY_USAGE,
        THROUGHPUT,
        JITTER,
        WCET_ANALYSIS
    };

    enum class ComponentType {
        FCC,
        AFD_MODE_MANAGER,
        SENSOR_INTERFACE,
        DATA_FUSION,
        FEP,
        STALL_PROTECTION,
        CONTROL_LAW
    };

    struct PerformanceRequirement {
        std::string requirementId;
        MeasurementType type;
        double threshold;
        std::string unit;
        DesignAssuranceLevel dal;
        std::string description;
    };

    struct WCETAnalysis {
        double observedMaxTime;
        double estimatedWCET;
        double safetyMargin;
        size_t executionPaths;
        std::vector<std::string> criticalPaths;
        bool meetsRequirement;
    };

    struct LatencyProfile {
        double minLatency;
        double maxLatency;
        double avgLatency;
        double p95Latency;
        double p99Latency;
        double jitter;
        size_t sampleCount;
    };

    struct CPUProfile {
        double peakUtilization;
        double avgUtilization;
        double idleTime;
        std::map<std::thread::id, double> threadUtilization;
        size_t contextSwitches;
        size_t sampleCount;
    };

    struct MemoryProfile {
        size_t peakHeapUsage;
        size_t peakStackUsage;
        size_t currentHeapUsage;
        size_t currentStackUsage;
        size_t allocationCount;
        size_t deallocationCount;
        std::vector<std::pair<std::string, size_t>> largestAllocations;
    };

    struct ThroughputMetrics {
        double messagesPerSecond;
        double bytesPerSecond;
        double peakThroughput;
        double sustainedThroughput;
        size_t droppedMessages;
    };

    struct ComponentPerformanceProfile {
        ComponentType component;
        std::string componentName;
        std::chrono::system_clock::time_point timestamp;
        
        // Timing metrics
        std::map<std::string, LatencyProfile> functionLatencies;
        WCETAnalysis wcetAnalysis;
        
        // Resource metrics
        CPUProfile cpuProfile;
        MemoryProfile memoryProfile;
        
        // Throughput metrics
        ThroughputMetrics throughput;
        
        // Compliance status
        std::map<std::string, bool> requirementsMet;
        DesignAssuranceLevel assignedDAL;
    };

    class ExecutionTimeTracker {
    public:
        ExecutionTimeTracker(const std::string& functionName, 
                           PerformanceMeasurementTools* tools,
                           ComponentType component);
        ~ExecutionTimeTracker();
        
        void markPhase(const std::string& phaseName);
        void recordMetric(const std::string& metricName, double value);
        
    private:
        std::string functionName_;
        PerformanceMeasurementTools* tools_;
        ComponentType component_;
        std::chrono::high_resolution_clock::time_point startTime_;
        std::map<std::string, std::chrono::high_resolution_clock::time_point> phaseTimings_;
        std::map<std::string, double> metrics_;
    };

    class MemoryTracker {
    public:
        static void startTracking();
        static void stopTracking();
        static MemoryProfile getProfile();
        static void recordAllocation(size_t size, const std::string& location);
        static void recordDeallocation(size_t size);
        
    private:
        static std::atomic<bool> tracking_;
        static std::atomic<size_t> currentHeapUsage_;
        static std::atomic<size_t> peakHeapUsage_;
        static std::atomic<size_t> allocationCount_;
        static std::atomic<size_t> deallocationCount_;
        static std::mutex allocationMutex_;
        static std::vector<std::pair<std::string, size_t>> largestAllocations_;
    };

    class CPUMonitor {
    public:
        CPUMonitor();
        void startMonitoring();
        void stopMonitoring();
        CPUProfile getProfile() const;
        
    private:
        void monitoringThread();
        
        std::atomic<bool> monitoring_;
        std::thread monitorThread_;
        mutable std::mutex dataMutex_;
        CPUProfile profile_;
        std::chrono::high_resolution_clock::time_point lastSampleTime_;
        double lastProcessCpuTimeSeconds_;
    };

    class LatencyAnalyzer {
    public:
        void recordLatency(const std::string& operation, double latencyMs);
        LatencyProfile getProfile(const std::string& operation) const;
        void analyzeJitter(const std::string& operation);
        bool meetsLatencyRequirement(const std::string& operation, double maxLatencyMs) const;
        
    private:
        mutable std::mutex dataMutex_;
        std::map<std::string, std::vector<double>> latencyData_;
        std::map<std::string, LatencyProfile> profiles_;
    };

    class WCETAnalyzer {
    public:
        void startPathAnalysis(const std::string& function);
        void recordExecutionPath(const std::string& function, const std::string& path, double executionTime);
        void endPathAnalysis(const std::string& function);
        WCETAnalysis getAnalysis(const std::string& function) const;
        
    private:
        mutable std::mutex dataMutex_;
        std::map<std::string, std::map<std::string, double>> executionPaths_;
        std::map<std::string, WCETAnalysis> analyses_;
    };

    class ThroughputMonitor {
    public:
        ThroughputMonitor();
        void recordMessage(size_t sizeBytes);
        void recordDroppedMessage();
        ThroughputMetrics getMetrics() const;
        void reset();
        
    private:
        mutable std::mutex dataMutex_;
        std::chrono::high_resolution_clock::time_point startTime_;
        std::atomic<size_t> messageCount_;
        std::atomic<size_t> totalBytes_;
        std::atomic<size_t> droppedMessages_;
        std::queue<std::pair<std::chrono::high_resolution_clock::time_point, size_t>> recentMessages_;
    };

public:
    static PerformanceMeasurementTools& getInstance();
    
    // Registration and configuration
    void registerComponent(ComponentType component, const std::string& name, DesignAssuranceLevel dal);
    void registerRequirement(const PerformanceRequirement& requirement);
    
    // Measurement interfaces
    ExecutionTimeTracker trackExecution(const std::string& functionName, ComponentType component);
    void recordLatency(ComponentType component, const std::string& operation, double latencyMs);
    void recordThroughput(ComponentType component, size_t messageSize);
    
    // Analysis interfaces
    ComponentPerformanceProfile getComponentProfile(ComponentType component) const;
    std::vector<ComponentPerformanceProfile> getAllProfiles() const;
    bool verifyPerformanceRequirements(ComponentType component) const;
    
    // Reporting interfaces
    void generatePerformanceReport(const std::string& filename) const;
    void generateDO178CComplianceReport(const std::string& filename) const;
    void exportMetricsToCSV(const std::string& filename) const;
    
    // Real-time monitoring
    void enableRealTimeMonitoring(bool enable);
    void setAlertCallback(std::function<void(const std::string&)> callback);
    
    // WCET analysis
    void performWCETAnalysis(ComponentType component);
    WCETAnalysis getWCETAnalysis(ComponentType component, const std::string& function) const;
    
    // Memory analysis
    void startMemoryProfiling();
    void stopMemoryProfiling();
    MemoryProfile getMemoryProfile(ComponentType component) const;
    
    // CPU analysis
    void startCPUProfiling();
    void stopCPUProfiling();
    CPUProfile getCPUProfile(ComponentType component) const;
    
private:
    PerformanceMeasurementTools();
    ~PerformanceMeasurementTools() = default;
    PerformanceMeasurementTools(const PerformanceMeasurementTools&) = delete;
    PerformanceMeasurementTools& operator=(const PerformanceMeasurementTools&) = delete;
    
    void checkThresholds(ComponentType component);
    void recordViolation(ComponentType component, const std::string& requirement, double measured, double threshold);
    
    mutable std::mutex dataMutex_;
    std::map<ComponentType, ComponentPerformanceProfile> componentProfiles_;
    std::map<std::string, PerformanceRequirement> requirements_;
    std::map<ComponentType, std::unique_ptr<LatencyAnalyzer>> latencyAnalyzers_;
    std::map<ComponentType, std::unique_ptr<WCETAnalyzer>> wcetAnalyzers_;
    std::map<ComponentType, std::unique_ptr<ThroughputMonitor>> throughputMonitors_;
    std::map<ComponentType, std::unique_ptr<CPUMonitor>> cpuMonitors_;
    
    std::atomic<bool> realTimeMonitoringEnabled_;
    std::function<void(const std::string&)> alertCallback_;
    
    // Integration with existing certification infrastructure
    CertificationManager& certManager_;
};

// Macros for convenient performance tracking
#define TRACK_EXECUTION(function, component) \
    PerformanceMeasurementTools::ExecutionTimeTracker _tracker(function, \
        &PerformanceMeasurementTools::getInstance(), component)

#define TRACK_PHASE(phase) \
    if (_tracker) _tracker.markPhase(phase)

#define RECORD_METRIC(name, value) \
    if (_tracker) _tracker.recordMetric(name, value)

// DO-178C specific performance requirements mapping
class DO178CPerformanceRequirements {
public:
    static std::vector<PerformanceMeasurementTools::PerformanceRequirement> getFCCRequirements();
    static std::vector<PerformanceMeasurementTools::PerformanceRequirement> getAFDRequirements();
    static std::vector<PerformanceMeasurementTools::PerformanceRequirement> getSensorInterfaceRequirements();
    static std::vector<PerformanceMeasurementTools::PerformanceRequirement> getFEPRequirements();
    static std::vector<PerformanceMeasurementTools::PerformanceRequirement> getStallProtectionRequirements();
    
    static bool validateAgainstStandard(const PerformanceMeasurementTools::ComponentPerformanceProfile& profile);
};

// Performance test harness for certification
class PerformanceTestHarness {
public:
    explicit PerformanceTestHarness(PerformanceMeasurementTools& perfTools)
        : perfTools_(perfTools) {}

    struct TestScenario {
        std::string name;
        std::function<void()> setup;
        std::function<void()> execute;
        std::function<void()> teardown;
        std::map<std::string, double> expectedMetrics;
        DesignAssuranceLevel dal;
    };

    void addScenario(const TestScenario& scenario);
    void runScenario(const std::string& scenarioName);
    void runAllScenarios();
    
    struct TestResult {
        std::string scenarioName;
        bool passed;
        std::map<std::string, double> measuredMetrics;
        std::map<std::string, bool> requirementsMet;
        std::string failureReason;
    };
    
    std::vector<TestResult> getResults() const;
    void generateTestReport(const std::string& filename) const;
    
private:
    std::vector<TestScenario> scenarios_;
    std::vector<TestResult> results_;
    PerformanceMeasurementTools& perfTools_;
};
