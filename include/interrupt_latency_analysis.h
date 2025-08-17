#pragma once

#include <string>
#include <vector>
#include <map>
#include <set>
#include <memory>
#include <chrono>
#include <atomic>
#include <optional>
#include "certification.h"
#include "wcet_analysis_tools.h"
#include "jitter_analysis.h"
#include "deterministic_scheduler.h"

namespace ap {

/**
 * @brief Formal Interrupt Response Time Bounds Analysis for DO-178C
 *
 * Provides formal analysis and verification of interrupt latency bounds
 * for safety-critical autopilot systems requiring deterministic response times
 */
class InterruptLatencyAnalysis {
public:
    /**
     * @brief Interrupt type classification
     */
    enum class InterruptType {
        HARDWARE_TIMER,      // Timer interrupts
        EXTERNAL_PIN,        // External pin interrupts
        DMA_COMPLETE,        // DMA completion interrupts
        UART_RX_TX,          // UART receive/transmit
        SPI_TRANSFER,        // SPI transfer complete
        I2C_EVENT,           // I2C event/error
        ADC_CONVERSION,      // ADC conversion complete
        PWM_COMPARE,         // PWM compare match
        SYSTEM_TICK,         // System tick (RTOS)
        WATCHDOG,            // Watchdog timer
        FAULT_EXCEPTION,     // Fault/exception handlers
        SOFTWARE_TRIGGERED   // Software interrupts
    };

    /**
     * @brief Interrupt priority level
     */
    enum class PriorityLevel {
        CRITICAL,      // Highest priority (safety-critical)
        HIGH,          // High priority
        MEDIUM,        // Medium priority
        LOW,           // Low priority
        DEFERRED       // Deferred/background processing
    };

    /**
     * @brief Latency component breakdown
     */
    struct LatencyComponents {
        double hardware_latency_ns;      // Hardware interrupt latency
        double kernel_entry_ns;          // Kernel entry overhead
        double context_save_ns;          // Context save time
        double priority_resolution_ns;   // Priority resolution time
        double handler_execution_ns;     // ISR execution time
        double context_restore_ns;       // Context restore time
        double kernel_exit_ns;           // Kernel exit overhead
        double cache_effects_ns;         // Cache-related delays
        double bus_contention_ns;        // Bus contention delays
        double critical_section_delay_ns; // Critical section blocking
    };

    /**
     * @brief Interrupt specification
     */
    struct InterruptSpecification {
        std::string interrupt_name;
        InterruptType type;
        PriorityLevel priority;
        uint32_t vector_number;
        double max_frequency_hz;         // Maximum interrupt frequency
        double min_interarrival_ns;      // Minimum time between interrupts
        double handler_wcet_ns;          // Handler WCET
        bool is_nested;                  // Can be nested
        bool is_maskable;                // Can be masked
        std::set<std::string> shared_resources; // Shared resources accessed
        std::string source_file;         // ISR implementation file
        DevelopmentAssuranceLevel dal;   // DAL level
    };

    /**
     * @brief Interrupt response time bound
     */
    struct ResponseTimeBound {
        std::string interrupt_name;
        double best_case_latency_ns;     // Best-case response time
        double worst_case_latency_ns;    // Worst-case response time
        double average_latency_ns;       // Average response time
        double jitter_ns;                // Response time jitter
        LatencyComponents wcl_breakdown; // Worst-case latency breakdown
        double confidence_level;         // Statistical confidence
        bool meets_requirement;          // Meets timing requirement
        std::string blocking_scenario;   // Worst-case blocking scenario
    };

    /**
     * @brief Interrupt timing requirement
     */
    struct InterruptRequirement {
        std::string requirement_id;
        std::string interrupt_name;
        double max_latency_ns;           // Maximum allowed latency
        double max_jitter_ns;            // Maximum allowed jitter
        double min_interarrival_ns;      // Minimum interarrival time
        PriorityLevel required_priority; // Required priority level
        std::string rationale;           // Requirement rationale
        DevelopmentAssuranceLevel dal;
    };

    /**
     * @brief Blocking analysis result
     */
    struct BlockingAnalysis {
        std::string interrupt_name;
        std::vector<std::string> blocking_sources; // Sources of blocking
        std::map<std::string, double> blocking_times_ns; // Blocking time per source
        double total_blocking_time_ns;   // Total blocking time
        std::string critical_instant;    // Critical instant scenario
        std::vector<std::string> priority_inversions; // Priority inversion cases
    };

    /**
     * @brief System-wide interrupt analysis
     */
    struct SystemInterruptAnalysis {
        std::map<std::string, ResponseTimeBound> interrupt_bounds;
        std::map<std::string, BlockingAnalysis> blocking_analysis;
        std::vector<std::string> priority_inversions;
        std::map<PriorityLevel, size_t> interrupts_per_priority;
        double system_utilization;       // Total interrupt utilization
        bool schedulability_proven;      // System is schedulable
        std::string schedulability_test; // Test method used
    };

    /**
     * @brief Analysis configuration
     */
    struct AnalysisConfiguration {
        bool analyze_nested_interrupts;
        bool analyze_critical_sections;
        bool analyze_priority_inheritance;
        bool consider_cache_effects;
        bool consider_dma_interference;
        bool consider_multicore_effects;
        size_t max_nesting_depth;
        double cpu_frequency_hz;
        double bus_frequency_hz;
        std::string architecture;        // CPU architecture
        std::map<std::string, double> overhead_constants;
    };

    /**
     * @brief Formal verification result
     */
    struct FormalVerificationResult {
        std::string property;            // Property verified
        bool is_verified;                // Verification result
        std::string proof_method;        // Method used
        std::string counterexample;      // Counterexample if failed
        double verification_time_seconds; // Time taken
        std::vector<std::string> assumptions; // Verification assumptions
    };

public:
    /**
     * @brief Get singleton instance
     */
    static InterruptLatencyAnalysis& getInstance();

    /**
     * @brief Configure analysis
     */
    void configure(const AnalysisConfiguration& config);

    /**
     * @brief Register interrupt specification
     */
    void registerInterrupt(const InterruptSpecification& spec);

    /**
     * @brief Add timing requirement
     */
    void addRequirement(const InterruptRequirement& requirement);

    /**
     * @brief Analyze interrupt response time
     * @param interrupt_name Interrupt to analyze
     * @return Response time bound
     */
    ResponseTimeBound analyzeResponseTime(const std::string& interrupt_name);

    /**
     * @brief Perform blocking analysis
     * @param interrupt_name Interrupt to analyze
     * @return Blocking analysis result
     */
    BlockingAnalysis analyzeBlocking(const std::string& interrupt_name);

    /**
     * @brief Analyze system-wide interrupt behavior
     * @return System interrupt analysis
     */
    SystemInterruptAnalysis analyzeSystem();

    /**
     * @brief Calculate worst-case latency
     * @param interrupt_name Interrupt name
     * @param include_blocking Include blocking time
     * @return Worst-case latency in nanoseconds
     */
    double calculateWorstCaseLatency(const std::string& interrupt_name,
                                   bool include_blocking = true);

    /**
     * @brief Verify timing requirement
     * @param requirement_id Requirement to verify
     * @return true if requirement is met
     */
    bool verifyRequirement(const std::string& requirement_id);

    /**
     * @brief Verify all timing requirements
     * @return Map of requirement ID to verification result
     */
    std::map<std::string, bool> verifyAllRequirements();

    /**
     * @brief Perform schedulability analysis
     * @return true if system is schedulable
     */
    bool performSchedulabilityAnalysis();

    /**
     * @brief Detect priority inversions
     * @return Vector of priority inversion scenarios
     */
    std::vector<std::string> detectPriorityInversions();

    /**
     * @brief Calculate interrupt utilization
     * @return Map of interrupt to CPU utilization
     */
    std::map<std::string, double> calculateUtilization();

    /**
     * @brief Formal verification of timing properties
     * @param property Property to verify
     * @return Formal verification result
     */
    FormalVerificationResult verifyFormalProperty(const std::string& property);

    /**
     * @brief Generate interrupt timing report
     * @param output_path Output file path
     */
    void generateTimingReport(const std::string& output_path);

    /**
     * @brief Generate DO-178C certification evidence
     * @param output_dir Output directory
     */
    void generateCertificationEvidence(const std::string& output_dir);

    /**
     * @brief Monitor runtime interrupt latency
     * @param enable Enable/disable monitoring
     */
    void enableRuntimeMonitoring(bool enable);

    /**
     * @brief Get runtime latency statistics
     * @param interrupt_name Interrupt name
     * @return Runtime statistics
     */
    std::optional<JitterAnalysis::JitterStatistics> getRuntimeStatistics(
        const std::string& interrupt_name);

    /**
     * @brief Optimize interrupt configuration
     * @return Optimization recommendations
     */
    std::vector<std::string> generateOptimizationRecommendations();

    /**
     * @brief Verify autopilot interrupt timing
     * @return true if all autopilot interrupts meet requirements
     */
    bool verifyAutopilotInterrupts();

private:
    InterruptLatencyAnalysis();
    ~InterruptLatencyAnalysis() = default;
    InterruptLatencyAnalysis(const InterruptLatencyAnalysis&) = delete;
    InterruptLatencyAnalysis& operator=(const InterruptLatencyAnalysis&) = delete;

    // Analysis methods
    LatencyComponents decomposeLatency(const InterruptSpecification& spec);
    double calculateHardwareLatency(const InterruptSpecification& spec);
    double calculateKernelOverhead(const InterruptSpecification& spec);
    double calculateContextSwitchTime();
    double calculateCacheEffects(const InterruptSpecification& spec);
    double calculateBusContention(const InterruptSpecification& spec);
    
    // Blocking analysis
    std::vector<std::string> findBlockingSources(const std::string& interrupt_name);
    double calculateBlockingTime(const std::string& blocker,
                               const std::string& blocked);
    std::string findCriticalInstant(const std::string& interrupt_name);
    
    // Schedulability tests
    bool rateMonotonicTest();
    bool responseTimeAnalysis();
    bool utilizationBoundTest();
    
    // Formal methods
    std::string generateTimingAutomaton(const InterruptSpecification& spec);
    bool modelCheckProperty(const std::string& automaton,
                          const std::string& property);
    
    // Data members
    mutable std::mutex mutex_;
    AnalysisConfiguration config_;
    std::map<std::string, InterruptSpecification> interrupts_;
    std::map<std::string, InterruptRequirement> requirements_;
    std::map<std::string, ResponseTimeBound> response_bounds_;
    std::map<std::string, BlockingAnalysis> blocking_results_;
    std::atomic<bool> monitoring_enabled_;
    
    // Runtime monitoring data
    std::map<std::string, std::vector<double>> runtime_latencies_;
    
    // Integration with other tools
    WCETAnalysisTools& wcet_tools_;
    JitterAnalysis& jitter_tools_;
    DeterministicScheduler& scheduler_;
};

/**
 * @brief Interrupt latency profiler
 */
class InterruptLatencyProfiler {
public:
    /**
     * @brief Start profiling an interrupt
     * @param interrupt_name Interrupt name
     */
    static void startProfiling(const std::string& interrupt_name);
    
    /**
     * @brief Record interrupt entry
     * @param interrupt_name Interrupt name
     */
    static void recordEntry(const std::string& interrupt_name);
    
    /**
     * @brief Record interrupt exit
     * @param interrupt_name Interrupt name
     */
    static void recordExit(const std::string& interrupt_name);
    
    /**
     * @brief Get profiling results
     * @param interrupt_name Interrupt name
     * @return Latency statistics
     */
    static std::optional<JitterAnalysis::JitterStatistics> getResults(
        const std::string& interrupt_name);
    
private:
    static thread_local std::map<std::string, 
        std::chrono::high_resolution_clock::time_point> entry_times_;
    static std::map<std::string, std::vector<double>> latency_samples_;
    static std::mutex data_mutex_;
};

/**
 * @brief Autopilot interrupt configuration
 */
class AutopilotInterruptConfig {
public:
    /**
     * @brief Configure FCC interrupt requirements
     */
    static void configureFCCInterrupts(InterruptLatencyAnalysis& analyzer);
    
    /**
     * @brief Configure sensor interrupt requirements
     */
    static void configureSensorInterrupts(InterruptLatencyAnalysis& analyzer);
    
    /**
     * @brief Configure control loop timer requirements
     */
    static void configureControlLoopTimers(InterruptLatencyAnalysis& analyzer);
    
    /**
     * @brief Configure safety monitor interrupts
     */
    static void configureSafetyMonitors(InterruptLatencyAnalysis& analyzer);
    
    /**
     * @brief Verify all autopilot interrupt configurations
     * @return true if all configurations valid
     */
    static bool verifyAllConfigurations();
    
    /**
     * @brief Generate interrupt mapping documentation
     * @param output_path Output file path
     */
    static void generateInterruptMap(const std::string& output_path);
};

// Interrupt profiling macros
#define ISR_ENTRY(name) \
    InterruptLatencyProfiler::recordEntry(name)

#define ISR_EXIT(name) \
    InterruptLatencyProfiler::recordExit(name)

// Interrupt handler declaration with profiling
#define DECLARE_ISR(name) \
    extern "C" void name##_Handler(); \
    extern "C" void name##_Handler_Profiled() { \
        ISR_ENTRY(#name); \
        name##_Handler(); \
        ISR_EXIT(#name); \
    }

} // namespace ap