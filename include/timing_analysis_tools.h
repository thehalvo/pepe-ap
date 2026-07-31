#pragma once

#include <chrono>
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <mutex>
#include <atomic>
#include <functional>
#include "certification.h"
#include "performance_measurement_tools.h"

// Advanced timing analysis tools for DO-178C certification
class TimingAnalysisTools {
public:
    // Timing requirement types per DO-178C
    enum class TimingRequirementType {
        WORST_CASE_EXECUTION_TIME,    // WCET
        AVERAGE_EXECUTION_TIME,       // AET
        BEST_CASE_EXECUTION_TIME,     // BCET
        DEADLINE,                     // Hard real-time deadline
        RESPONSE_TIME,                // End-to-end response time
        JITTER,                       // Timing variation
        PERIOD                        // Task period
    };

    // Timing analysis methods
    enum class AnalysisMethod {
        STATIC_ANALYSIS,              // Code path analysis
        DYNAMIC_MEASUREMENT,          // Runtime measurement
        HYBRID_ANALYSIS,              // Combination of static and dynamic
        PROBABILISTIC                 // Statistical analysis
    };

    struct TimingRequirement {
        std::string requirementId;
        std::string functionName;
        TimingRequirementType type;
        double threshold;             // in milliseconds
        double safetyMargin;          // percentage
        DesignAssuranceLevel dal;
        std::string rationale;
    };

    struct TimingMeasurement {
        std::chrono::high_resolution_clock::time_point timestamp;
        double executionTime;         // milliseconds
        double cpuTime;               // milliseconds
        double waitTime;              // milliseconds
        size_t contextSwitches;
        size_t cacheStats;
        std::string executionPath;
    };

    struct TimingAnalysisResult {
        std::string functionName;
        AnalysisMethod method;
        
        // Statistical results
        double wcet;                  // Worst-case execution time
        double bcet;                  // Best-case execution time
        double aet;                   // Average execution time
        double standardDeviation;
        double variance;
        
        // Percentiles
        double p50;                   // Median
        double p95;
        double p99;
        double p999;
        
        // Analysis metadata
        size_t sampleSize;
        size_t executionPaths;
        double confidence;            // Statistical confidence level
        
        // Compliance
        bool meetsRequirements;
        std::vector<std::string> violations;
        
        // Detailed path analysis
        std::map<std::string, double> pathTimings;
        std::vector<std::string> criticalPaths;
    };

    struct DeadlineAnalysis {
        std::string taskName;
        double deadline;              // milliseconds
        double responseTime;          // milliseconds
        double slack;                 // deadline - responseTime
        double utilizationFactor;     // responseTime / deadline
        size_t missedDeadlines;
        size_t totalExecutions;
        double deadlineMissRate;
    };

    struct SchedulabilityAnalysis {
        double systemUtilization;
        bool isSchedulable;
        std::vector<DeadlineAnalysis> taskAnalyses;
        std::string schedulingPolicy; // e.g., "Rate Monotonic", "EDF"
        double worstCaseResponseTime;
    };

    // Advanced timing profiler for DO-178C
    class TimingProfiler {
    public:
        TimingProfiler(const std::string& functionName, TimingAnalysisTools* tools);
        ~TimingProfiler();
        
        void enterSection(const std::string& sectionName);
        void exitSection(const std::string& sectionName);
        void recordBranch(const std::string& branchId, bool taken);
        void recordLoop(const std::string& loopId, size_t iterations);
        void recordCacheStats(size_t hits, size_t misses);
        
        TimingMeasurement getMeasurement() const;
        
    private:
        std::string functionName_;
        TimingAnalysisTools* tools_;
        std::chrono::high_resolution_clock::time_point startTime_;
        std::chrono::high_resolution_clock::time_point startCpuTime_;
        
        struct SectionTiming {
            std::chrono::high_resolution_clock::time_point enterTime;
            double accumulatedTime;
            size_t count;
        };
        
        std::map<std::string, SectionTiming> sectionTimings_;
        std::map<std::string, size_t> branchCoverage_;
        std::map<std::string, std::vector<size_t>> loopIterations_;
        size_t cacheHits_;
        size_t cacheMisses_;
        size_t contextSwitches_;
        std::string executionPath_;
    };

    // Static timing analysis support
    class StaticAnalyzer {
    public:
        struct CodeBlock {
            std::string blockId;
            double nominalTime;       // microseconds
            double worstCaseTime;     // microseconds
            std::vector<std::string> dependencies;
            bool hasLoop;
            size_t maxIterations;
            bool hasConditional;
        };
        
        struct ControlFlowGraph {
            std::map<std::string, CodeBlock> blocks;
            std::map<std::string, std::vector<std::string>> edges;
            std::string entryBlock;
            std::vector<std::string> exitBlocks;
        };
        
        void addCodeBlock(const CodeBlock& block);
        void addEdge(const std::string& from, const std::string& to);
        double calculateWCET() const;
        std::vector<std::string> findCriticalPath() const;
        size_t getBlockCount() const { return cfg_.blocks.size(); }

    private:
        ControlFlowGraph cfg_;
        mutable std::map<std::string, double> wcetCache_;
    };

public:
    static TimingAnalysisTools& getInstance();
    
    // Requirement management
    void registerTimingRequirement(const TimingRequirement& requirement);
    std::vector<TimingRequirement> getRequirements(const std::string& functionName) const;
    
    // Timing measurement
    void recordTiming(const std::string& functionName, const TimingMeasurement& measurement);
    TimingProfiler createProfiler(const std::string& functionName);
    
    // Analysis functions
    TimingAnalysisResult analyzeFunction(const std::string& functionName, 
                                       AnalysisMethod method = AnalysisMethod::HYBRID_ANALYSIS);
    SchedulabilityAnalysis analyzeSchedulability(const std::vector<std::string>& taskNames);
    
    // WCET analysis
    void performStaticWCETAnalysis(const std::string& functionName, const StaticAnalyzer::ControlFlowGraph& cfg);
    double getEstimatedWCET(const std::string& functionName) const;
    
    // Deadline monitoring
    void registerDeadline(const std::string& taskName, double deadlineMs);
    void recordTaskExecution(const std::string& taskName, double executionTimeMs);
    DeadlineAnalysis getDeadlineAnalysis(const std::string& taskName) const;
    
    // DO-178C compliance verification
    bool verifyTimingRequirements(const std::string& functionName) const;
    std::vector<std::string> getTimingViolations() const;
    
    // Reporting
    void generateTimingReport(const std::string& filename) const;
    void generateWCETReport(const std::string& filename) const;
    void exportTimingData(const std::string& filename) const;
    
    // Real-time monitoring
    void enableDeadlineMonitoring(bool enable);
    void setDeadlineMissCallback(std::function<void(const std::string&, double)> callback);
    
    // Configuration
    void setConfidenceLevel(double confidence); // For statistical analysis
    void setSafetyMargin(double margin);         // Global safety margin
    
private:
    TimingAnalysisTools();
    ~TimingAnalysisTools() = default;
    TimingAnalysisTools(const TimingAnalysisTools&) = delete;
    TimingAnalysisTools& operator=(const TimingAnalysisTools&) = delete;
    
    TimingAnalysisResult performDynamicAnalysis(const std::string& functionName);
    TimingAnalysisResult performStaticAnalysis(const std::string& functionName);
    TimingAnalysisResult performHybridAnalysis(const std::string& functionName);
    TimingAnalysisResult performProbabilisticAnalysis(const std::string& functionName);
    
    double calculatePercentile(const std::vector<double>& sortedData, double percentile) const;
    void checkDeadlines(const std::string& taskName, double executionTime);
    
    mutable std::mutex dataMutex_;
    std::map<std::string, std::vector<TimingRequirement>> requirements_;
    std::map<std::string, std::vector<TimingMeasurement>> measurements_;
    std::map<std::string, TimingAnalysisResult> analysisResults_;
    std::map<std::string, DeadlineAnalysis> deadlineAnalyses_;
    std::map<std::string, StaticAnalyzer> staticAnalyzers_;
    
    double confidenceLevel_;
    double globalSafetyMargin_;
    std::atomic<bool> deadlineMonitoringEnabled_;
    std::function<void(const std::string&, double)> deadlineMissCallback_;
    
    // Integration with performance measurement tools
    PerformanceMeasurementTools& perfTools_;
};

// Specialized timing analysis for autopilot components
class AutopilotTimingAnalysis {
public:
    // FCC timing breakdown
    struct FCCTimingBreakdown {
        double sensorReadTime;
        double dataValidationTime;
        double controlLawComputationTime;
        double actuatorCommandTime;
        double healthMonitoringTime;
        double totalCycleTime;
    };
    
    // AFD timing breakdown
    struct AFDTimingBreakdown {
        double modeLogicTime;
        double transitionValidationTime;
        double commandGenerationTime;
        double annunciationTime;
        double totalProcessingTime;
    };
    
    // Sensor fusion timing breakdown
    struct SensorFusionTimingBreakdown {
        double dataAcquisitionTime;
        double filteringTime;
        double fusionAlgorithmTime;
        double validationTime;
        double totalFusionTime;
    };
    
    static FCCTimingBreakdown analyzeFCCTiming();
    static AFDTimingBreakdown analyzeAFDTiming();
    static SensorFusionTimingBreakdown analyzeSensorFusionTiming();
    
    // DO-178C specific timing requirements
    static std::vector<TimingAnalysisTools::TimingRequirement> getDO178CTimingRequirements();
    
    // Timing test cases for certification
    static void runTimingTestSuite(const std::string& outputFile);
};

// Utility macros for timing analysis
#define TIMING_PROFILER(function) \
    TimingAnalysisTools::TimingProfiler _profiler(function, &TimingAnalysisTools::getInstance())

#define TIMING_SECTION(section) \
    _profiler.enterSection(section); \
    auto _section_guard = std::unique_ptr<void, std::function<void(void*)>>( \
        nullptr, [&](void*) { _profiler.exitSection(section); })

#define RECORD_BRANCH(branch, taken) \
    _profiler.recordBranch(branch, taken)

#define RECORD_LOOP(loop, iterations) \
    _profiler.recordLoop(loop, iterations)