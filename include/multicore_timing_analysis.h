#ifndef MULTICORE_TIMING_ANALYSIS_H
#define MULTICORE_TIMING_ANALYSIS_H

#include <cstdint>
#include <vector>
#include <map>
#include <set>
#include <string>
#include <chrono>
#include <memory>
#include <optional>
#include <functional>
#include <mutex>
#include "wcet_analysis_tools.h"
#include "timing_analysis_tools.h"
#include "cache_timing_wcet_analyzer.h"
#include "certification.h"
#include "ap_types.h"

namespace autopilot {
namespace performance {

/**
 * @brief Development Assurance Level for multi-core timing analysis
 *
 * Per DO-178C and CAST-32A requirements, multi-core timing interference
 * analysis rigor depends on the software DAL level.
 */
enum class MultiCoreAnalysisDAL {
    DAL_A,  // Most rigorous: formal proof of interference bounds required
    DAL_B,  // High rigor: deterministic bound analysis required
    DAL_C,  // Moderate: statistical bound analysis acceptable
    DAL_D,  // Low: basic interference estimation
    DAL_E   // Minimal: no multi-core analysis required
};

/**
 * @brief Type of inter-core interference
 */
enum class InterferenceType {
    SHARED_CACHE_CONTENTION,      // Contention for shared cache (L2, L3)
    MEMORY_BUS_ARBITRATION,       // Memory bus access arbitration delays
    MEMORY_CONTROLLER_QUEUE,      // Memory controller queuing delays
    CACHE_COHERENCE_TRAFFIC,      // MESI/MOESI protocol overhead
    INTERCONNECT_CONTENTION,      // On-chip interconnect contention
    SHARED_PERIPHERAL_ACCESS,     // Shared peripheral access delays
    IPI_LATENCY,                  // Inter-processor interrupt latency
    SPINLOCK_CONTENTION,          // Spinlock acquisition delays
    ATOMIC_OPERATION_DELAY,       // Atomic operation serialization
    DMA_CONTENTION,               // DMA controller contention
    POWER_THROTTLING              // Thermal/power induced frequency scaling
};

/**
 * @brief Memory access type for interference analysis
 */
enum class MemoryAccessType {
    LOCAL_CACHE_HIT,              // Access satisfied by local cache
    SHARED_CACHE_HIT,             // Access satisfied by shared cache
    MEMORY_READ,                  // Main memory read
    MEMORY_WRITE,                 // Main memory write
    UNCACHED_ACCESS,              // Uncached/device memory access
    ATOMIC_READ_MODIFY_WRITE,     // Atomic RMW operation
    CACHE_LINE_FILL,              // Cache line fill from memory
    CACHE_WRITEBACK               // Cache writeback to memory
};

/**
 * @brief Core configuration for multi-core analysis
 */
struct CoreConfiguration {
    uint32_t core_id;
    std::string core_name;
    double frequency_hz;
    uint32_t pipeline_depth;
    bool has_private_l1;
    bool has_private_l2;
    uint32_t memory_bus_width_bits;
    double memory_bandwidth_bytes_per_cycle;

    // Core affinity constraints
    std::set<std::string> assigned_tasks;
    bool is_safety_critical_core;
    ap::DesignAssuranceLevel dal;
};

/**
 * @brief Shared resource configuration
 */
struct SharedResourceConfig {
    std::string resource_name;
    InterferenceType interference_type;
    uint32_t arbitration_latency_cycles;
    uint32_t max_blocking_cycles;
    double bandwidth_bytes_per_second;
    std::set<uint32_t> sharing_cores;
    std::string arbitration_policy;  // "ROUND_ROBIN", "PRIORITY", "TDMA", etc.

    // For memory resources
    uint32_t queue_depth;
    uint32_t burst_length;
    uint32_t row_buffer_hit_latency_cycles;
    uint32_t row_buffer_miss_latency_cycles;
};

/**
 * @brief Task timing profile for multi-core analysis
 */
struct TaskMultiCoreProfile {
    std::string task_name;
    uint32_t assigned_core;
    std::chrono::microseconds period;
    std::chrono::microseconds deadline;
    std::chrono::nanoseconds solo_wcet;        // WCET when running alone

    // Memory access profile
    uint64_t memory_read_count;
    uint64_t memory_write_count;
    uint64_t atomic_operation_count;
    uint64_t cache_miss_count;
    double memory_bandwidth_bytes_per_second;

    // Synchronization profile
    std::vector<std::string> accessed_spinlocks;
    std::vector<std::string> accessed_shared_data;
    uint32_t ipi_send_count;
    uint32_t ipi_receive_count;
};

/**
 * @brief Per-interference-type timing bound
 */
struct InterferenceBound {
    InterferenceType type;
    std::chrono::nanoseconds worst_case_delay;
    std::chrono::nanoseconds typical_delay;
    double probability_of_worst_case;
    std::string analysis_method;
    std::string proof_annotation;
    double confidence_level;
    std::vector<std::string> contributing_tasks;
};

/**
 * @brief Memory bus interference analysis result
 */
struct MemoryBusInterferenceResult {
    std::string task_name;
    uint32_t task_core;

    // Bus access delays
    std::chrono::nanoseconds max_arbitration_delay;
    std::chrono::nanoseconds max_queuing_delay;
    std::chrono::nanoseconds max_total_bus_delay;

    // Per contending core analysis
    struct PerCoreContention {
        uint32_t contending_core;
        std::string contending_task;
        std::chrono::nanoseconds max_blocking_time;
        uint64_t max_blocking_accesses;
        double bandwidth_contention_factor;
    };
    std::vector<PerCoreContention> per_core_contention;

    // Aggregate statistics
    double effective_bandwidth_reduction;
    double bus_utilization_percentage;
    std::chrono::nanoseconds total_interference_wcet;
};

/**
 * @brief Cache coherence interference analysis result
 */
struct CacheCoherenceInterferenceResult {
    std::string task_name;

    // MESI/MOESI state transition overhead
    std::chrono::nanoseconds max_invalidation_delay;
    std::chrono::nanoseconds max_snoop_delay;
    std::chrono::nanoseconds max_writeback_delay;

    // False sharing analysis
    struct FalseSharingEvent {
        uintptr_t cache_line_address;
        std::string local_variable;
        std::string remote_variable;
        uint32_t invalidation_count;
        std::chrono::nanoseconds total_overhead;
    };
    std::vector<FalseSharingEvent> false_sharing_events;

    // Coherence traffic statistics
    uint64_t invalidation_count;
    uint64_t snoop_hit_count;
    uint64_t directory_lookup_count;
    std::chrono::nanoseconds total_coherence_overhead;
};

/**
 * @brief Inter-processor interrupt (IPI) timing analysis
 */
struct IPITimingResult {
    std::string source_task;
    std::string destination_task;
    uint32_t source_core;
    uint32_t destination_core;

    std::chrono::nanoseconds send_latency;
    std::chrono::nanoseconds delivery_latency;
    std::chrono::nanoseconds handler_latency;
    std::chrono::nanoseconds total_ipi_latency;

    // Worst case scenarios
    std::chrono::nanoseconds wcet_with_contention;
    std::string worst_case_scenario;
};

/**
 * @brief Synchronization primitive timing analysis
 */
struct SynchronizationTimingResult {
    std::string primitive_name;
    std::string primitive_type;  // "SPINLOCK", "MUTEX", "SEMAPHORE", "BARRIER"

    std::chrono::nanoseconds min_acquire_time;
    std::chrono::nanoseconds max_acquire_time;
    std::chrono::nanoseconds avg_acquire_time;

    // Contention analysis
    uint32_t max_waiters;
    std::chrono::nanoseconds max_blocking_time;
    std::vector<std::string> contending_tasks;

    // Timing anomalies
    bool exhibits_priority_inversion;
    std::string priority_inversion_scenario;
    std::chrono::nanoseconds priority_inversion_bound;
};

/**
 * @brief Complete multi-core WCET analysis result
 */
struct MultiCoreWCETResult {
    std::string task_name;
    uint32_t assigned_core;

    // Base timing
    std::chrono::nanoseconds solo_wcet;           // WCET when running alone
    std::chrono::nanoseconds multicore_wcet;      // WCET with all interference
    std::chrono::nanoseconds interference_delta;  // multicore_wcet - solo_wcet

    // Per-interference-type breakdown
    std::vector<InterferenceBound> interference_breakdown;

    // Detailed analysis results
    MemoryBusInterferenceResult memory_bus_interference;
    CacheCoherenceInterferenceResult coherence_interference;
    std::vector<SynchronizationTimingResult> synchronization_timing;
    std::vector<IPITimingResult> ipi_timing;

    // Schedulability
    bool meets_deadline;
    double utilization_with_interference;
    std::chrono::nanoseconds deadline;
    std::chrono::nanoseconds slack;

    // Analysis metadata
    MultiCoreAnalysisDAL dal;
    double analysis_confidence;
    std::string analysis_method;
    std::vector<std::string> assumptions;
};

/**
 * @brief System wide multi-core timing analysis
 */
struct SystemMultiCoreAnalysis {
    // Core configuration
    uint32_t num_cores;
    std::vector<CoreConfiguration> cores;
    std::vector<SharedResourceConfig> shared_resources;

    // Per-task results
    std::map<std::string, MultiCoreWCETResult> task_results;

    // System-level metrics
    double total_system_utilization;
    bool system_schedulable;
    std::string schedulability_test_used;

    // Interference hotspots
    struct InterferenceHotspot {
        InterferenceType type;
        std::string resource;
        std::chrono::nanoseconds total_system_impact;
        std::vector<std::string> affected_tasks;
        std::string mitigation_recommendation;
    };
    std::vector<InterferenceHotspot> hotspots;

    // Worst case scenarios
    std::string worst_case_task;
    std::chrono::nanoseconds worst_case_interference;
    std::vector<std::string> worst_case_scenario_description;
};

/**
 * @brief Multi-core timing certification evidence
 */
struct MultiCoreCertificationEvidence {
    std::string requirement_id;
    std::string requirement_text;
    MultiCoreAnalysisDAL dal;

    // Analysis results
    std::chrono::nanoseconds proven_wcet_bound;
    std::chrono::nanoseconds measured_wcet_max;
    double safety_margin;

    // Interference bounds
    std::map<InterferenceType, std::chrono::nanoseconds> interference_bounds;
    std::chrono::nanoseconds total_interference_bound;

    // CAST-32A compliance
    bool cast32a_compliant;
    std::vector<std::string> cast32a_objectives_met;
    std::vector<std::string> cast32a_mitigations;

    // Verification status
    bool requirement_verified;
    std::string verification_method;
    std::string verification_date;
    std::vector<std::string> verification_assumptions;

    // Traceability
    std::vector<std::string> traced_requirements;
    std::vector<std::string> traced_test_cases;
};

/**
 * @brief Configuration for multi-core timing analysis
 */
struct MultiCoreAnalysisConfig {
    MultiCoreAnalysisDAL target_dal = MultiCoreAnalysisDAL::DAL_B;
    uint32_t num_cores = 2;

    // Analysis method selection
    bool analyze_memory_bus_interference = true;
    bool analyze_cache_coherence = true;
    bool analyze_synchronization = true;
    bool analyze_ipi_timing = true;
    bool analyze_dma_interference = false;
    bool analyze_power_throttling = false;

    // Core configuration
    std::vector<CoreConfiguration> cores;
    std::vector<SharedResourceConfig> shared_resources;

    // Memory subsystem
    double memory_bandwidth_bytes_per_second = 4e9;
    uint32_t memory_latency_cycles = 100;
    std::string memory_arbitration_policy = "ROUND_ROBIN";

    // Cache configuration
    std::vector<autopilot::performance::CacheConfiguration> cache_hierarchy;
    std::string coherence_protocol = "MESI";  // "MESI", "MOESI", "MESIF"

    // Analysis precision
    double wcet_safety_factor = 1.2;
    double interference_safety_factor = 1.3;
    bool use_formal_methods = false;
    bool use_measurement_based_analysis = true;
    size_t measurement_sample_count = 1000;

    // Output
    bool generate_certification_evidence = true;
    bool generate_detailed_traces = false;
    std::string output_directory = "./multicore_timing_reports";
};

/**
 * @brief Multi-Core Timing Analysis Framework
 *
 * Provides formal analysis of timing interference between cores in
 * multi-core processor configurations per DO-178C DR-FCC-04 and CR-PT-05,
 * with CAST-32A multi-core certification guidance compliance.
 *
 * Key capabilities:
 * - Memory bus interference analysis with deterministic bounds
 * - Cache coherence protocol overhead analysis
 * - Shared resource contention modeling
 * - Inter-processor communication timing
 * - Synchronization primitive timing bounds
 * - DO-178C/CAST-32A certification evidence generation
 */
class MultiCoreTimingAnalyzer {
public:
    MultiCoreTimingAnalyzer();
    ~MultiCoreTimingAnalyzer();

    // Prevent copying
    MultiCoreTimingAnalyzer(const MultiCoreTimingAnalyzer&) = delete;
    MultiCoreTimingAnalyzer& operator=(const MultiCoreTimingAnalyzer&) = delete;

    /**
     * @brief Configure the analyzer
     * @param config Analysis configuration
     */
    void configure(const MultiCoreAnalysisConfig& config);

    /**
     * @brief Get current configuration
     * @return Current configuration
     */
    MultiCoreAnalysisConfig getConfiguration() const;

    /**
     * @brief Register a core configuration
     * @param core Core configuration
     */
    void registerCore(const CoreConfiguration& core);

    /**
     * @brief Register a shared resource
     * @param resource Shared resource configuration
     */
    void registerSharedResource(const SharedResourceConfig& resource);

    /**
     * @brief Register a task profile for analysis
     * @param profile Task multi-core profile
     */
    void registerTaskProfile(const TaskMultiCoreProfile& profile);

    // =========================================================================
    // Memory Bus Interference Analysis
    // =========================================================================

    /**
     * @brief Analyze memory bus interference for a task
     * @param task_name Task to analyze
     * @return Memory bus interference result
     */
    MemoryBusInterferenceResult analyzeMemoryBusInterference(
        const std::string& task_name);

    /**
     * @brief Compute worst case memory arbitration delay
     * @param task_name Task name
     * @param access_type Type of memory access
     * @return Worst case delay in nanoseconds
     */
    std::chrono::nanoseconds computeMemoryArbitrationDelay(
        const std::string& task_name,
        MemoryAccessType access_type);

    /**
     * @brief Compute memory bandwidth contention factor
     * @param task_name Task name
     * @param contending_tasks Tasks running concurrently
     * @return Bandwidth reduction factor (0.0 to 1.0)
     */
    double computeBandwidthContentionFactor(
        const std::string& task_name,
        const std::vector<std::string>& contending_tasks);

    // =========================================================================
    // Cache Coherence Analysis
    // =========================================================================

    /**
     * @brief Analyze cache coherence interference
     * @param task_name Task to analyze
     * @return Cache coherence interference result
     */
    CacheCoherenceInterferenceResult analyzeCacheCoherenceInterference(
        const std::string& task_name);

    /**
     * @brief Detect false sharing between tasks
     * @param task1 First task
     * @param task2 Second task
     * @return False sharing events detected
     */
    std::vector<CacheCoherenceInterferenceResult::FalseSharingEvent>
    detectFalseSharing(const std::string& task1, const std::string& task2);

    /**
     * @brief Compute invalidation traffic overhead
     * @param task_name Task name
     * @param shared_addresses Addresses shared with other cores
     * @return Total invalidation overhead
     */
    std::chrono::nanoseconds computeInvalidationOverhead(
        const std::string& task_name,
        const std::set<uintptr_t>& shared_addresses);

    // =========================================================================
    // Synchronization Timing Analysis
    // =========================================================================

    /**
     * @brief Analyze synchronization primitive timing
     * @param primitive_name Primitive name
     * @param primitive_type Type of primitive
     * @return Synchronization timing result
     */
    SynchronizationTimingResult analyzeSynchronizationTiming(
        const std::string& primitive_name,
        const std::string& primitive_type);

    /**
     * @brief Compute spinlock contention delay
     * @param spinlock_name Spinlock name
     * @param contending_tasks Tasks that may contend for the spinlock
     * @return Maximum contention delay
     */
    std::chrono::nanoseconds computeSpinlockContention(
        const std::string& spinlock_name,
        const std::vector<std::string>& contending_tasks);

    /**
     * @brief Detect priority inversion scenarios
     * @return List of priority inversion scenarios with bounds
     */
    std::vector<SynchronizationTimingResult> detectPriorityInversion();

    // =========================================================================
    // Inter-Processor Interrupt Analysis
    // =========================================================================

    /**
     * @brief Analyze IPI timing between tasks
     * @param source_task Source task sending IPI
     * @param dest_task Destination task receiving IPI
     * @return IPI timing result
     */
    IPITimingResult analyzeIPITiming(
        const std::string& source_task,
        const std::string& dest_task);

    /**
     * @brief Compute worst case IPI delivery latency
     * @param source_core Source core
     * @param dest_core Destination core
     * @return Worst case IPI latency
     */
    std::chrono::nanoseconds computeIPIWorstCaseLatency(
        uint32_t source_core,
        uint32_t dest_core);

    // =========================================================================
    // Complete Multi-Core WCET Analysis
    // =========================================================================

    /**
     * @brief Perform complete multi-core WCET analysis for a task
     * @param task_name Task to analyze
     * @return Complete multi-core WCET result
     */
    MultiCoreWCETResult analyzeTaskWCET(const std::string& task_name);

    /**
     * @brief Analyze complete system multi-core timing
     * @return System-wide analysis result
     */
    SystemMultiCoreAnalysis analyzeSystem();

    /**
     * @brief Compute total interference bound for a task
     * @param task_name Task name
     * @return Total interference bound
     */
    std::chrono::nanoseconds computeTotalInterferenceBound(
        const std::string& task_name);

    /**
     * @brief Identify interference hotspots in the system
     * @return List of interference hotspots with recommendations
     */
    std::vector<SystemMultiCoreAnalysis::InterferenceHotspot>
    identifyInterferenceHotspots();

    // =========================================================================
    // Schedulability Analysis
    // =========================================================================

    /**
     * @brief Perform multi-core schedulability analysis
     * @return true if system is schedulable
     */
    bool performSchedulabilityAnalysis();

    /**
     * @brief Compute response time bound with interference
     * @param task_name Task name
     * @return Response time bound
     */
    std::chrono::nanoseconds computeResponseTimeBound(
        const std::string& task_name);

    /**
     * @brief Check if task meets deadline with interference
     * @param task_name Task name
     * @return true if task meets deadline
     */
    bool checkDeadlineCompliance(const std::string& task_name);

    // =========================================================================
    // Certification Evidence Generation
    // =========================================================================

    /**
     * @brief Generate certification evidence for multi-core timing
     * @param requirement_id Requirement being verified
     * @param task_name Task analyzed
     * @param result Analysis result
     * @return Certification evidence
     */
    MultiCoreCertificationEvidence generateCertificationEvidence(
        const std::string& requirement_id,
        const std::string& task_name,
        const MultiCoreWCETResult& result);

    /**
     * @brief Generate CAST-32A compliance report
     * @param output_path Path to write report
     */
    void generateCAST32AReport(const std::string& output_path);

    /**
     * @brief Generate DO-178C multi-core timing report
     * @param output_path Path to write report
     * @param evidence Certification evidence
     */
    void generateDO178CReport(
        const std::string& output_path,
        const std::vector<MultiCoreCertificationEvidence>& evidence);

    /**
     * @brief Generate JSON certification report
     * @param output_path Path to write report
     * @param system_analysis System analysis result
     * @return JSON string
     */
    std::string generateJSONReport(
        const std::string& output_path,
        const SystemMultiCoreAnalysis& system_analysis);

    // =========================================================================
    // Requirement Verification
    // =========================================================================

    /**
     * @brief Verify multi-core timing against FCC cycle time requirement
     *
     * Per PR-FCC-01: The system shall complete each FCC iteration cycle
     * within 20 ms under all operating conditions, including multi-core
     * interference.
     *
     * @param fcc_task_name FCC task name
     * @return Verification result with evidence
     */
    struct FCCTimingVerificationResult {
        bool requirement_met;
        std::chrono::nanoseconds solo_wcet;
        std::chrono::nanoseconds interference_overhead;
        std::chrono::nanoseconds total_wcet;
        std::chrono::nanoseconds deadline;
        double margin_percentage;
        std::string evidence_summary;
        std::vector<InterferenceBound> interference_breakdown;
    };

    FCCTimingVerificationResult verifyFCCCycleTime(
        const std::string& fcc_task_name);

    /**
     * @brief Verify sensor pipeline latency with multi-core interference
     *
     * Per PR-SIF-04: End-to-end sensor pipeline latency < 50 ms.
     *
     * @param pipeline_tasks Tasks in sensor pipeline
     * @return Verification result
     */
    FCCTimingVerificationResult verifySensorPipelineLatency(
        const std::vector<std::string>& pipeline_tasks);

    /**
     * @brief Verify FEP response time with multi-core interference
     *
     * Per PR-FEP-01: Detect envelope exceedance and initiate override within 200 ms.
     *
     * @param fep_task_name FEP task name
     * @return Verification result
     */
    FCCTimingVerificationResult verifyFEPResponseTime(
        const std::string& fep_task_name);

    // =========================================================================
    // Integration
    // =========================================================================

    /**
     * @brief Integrate with main WCET analysis tools
     * @param wcet_tools Reference to WCET analysis tools
     */
    void integrateWithWCETTools(ap::WCETAnalysisTools& wcet_tools);

    /**
     * @brief Integrate with cache timing analyzer
     * @param cache_analyzer Reference to cache timing analyzer
     */
    void integrateWithCacheAnalyzer(CacheTimingWCETAnalyzer& cache_analyzer);

    /**
     * @brief Add multi-core interference to existing WCET result
     * @param wcet_result Existing WCET result
     * @param multicore_result Multi-core analysis result
     * @return Updated WCET result
     */
    ap::WCETAnalysisTools::WCETResult addMultiCoreInterference(
        const ap::WCETAnalysisTools::WCETResult& wcet_result,
        const MultiCoreWCETResult& multicore_result);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    // Internal analysis helpers
    std::chrono::nanoseconds computeMemoryAccessDelay(
        MemoryAccessType access_type,
        uint32_t core_id) const;

    std::chrono::nanoseconds computeCoherenceDelay(
        uint32_t source_core,
        uint32_t dest_core,
        bool is_write) const;

    std::chrono::nanoseconds computeInterconnectDelay(
        uint32_t source_core,
        uint32_t dest_core) const;

    double computeCoreUtilization(uint32_t core_id) const;

    std::vector<std::string> getContendingTasks(
        const std::string& task_name,
        InterferenceType interference_type) const;

    void updateInterferenceModel(
        const TaskMultiCoreProfile& profile);
};

/**
 * @brief Factory for creating multi-core timing analyzers
 */
class MultiCoreTimingAnalyzerFactory {
public:
    /**
     * @brief Create analyzer for DAL A (most rigorous)
     * @param num_cores Number of cores
     * @return Configured analyzer
     */
    static std::unique_ptr<MultiCoreTimingAnalyzer> createDALAAnalyzer(
        uint32_t num_cores);

    /**
     * @brief Create analyzer for DAL B
     * @param num_cores Number of cores
     * @return Configured analyzer
     */
    static std::unique_ptr<MultiCoreTimingAnalyzer> createDALBAnalyzer(
        uint32_t num_cores);

    /**
     * @brief Create analyzer for FCC multi-core timing verification
     * @param num_cores Number of cores
     * @return Configured analyzer
     */
    static std::unique_ptr<MultiCoreTimingAnalyzer> createFCCAnalyzer(
        uint32_t num_cores);

    /**
     * @brief Create analyzer for ARM Cortex-R5 dual-core configuration
     * @return Configured analyzer
     */
    static std::unique_ptr<MultiCoreTimingAnalyzer> createARMCortexR5DualCore();

    /**
     * @brief Create analyzer for NXP S32G dual-core configuration
     * @return Configured analyzer
     */
    static std::unique_ptr<MultiCoreTimingAnalyzer> createNXPS32GDualCore();

    /**
     * @brief Create analyzer for TI TMS570 dual-core lockstep configuration
     * @return Configured analyzer
     */
    static std::unique_ptr<MultiCoreTimingAnalyzer> createTITMS570LockStep();
};

/**
 * @brief Autopilot multi-core timing analysis utilities
 */
class AutopilotMultiCoreTimingAnalysis {
public:
    /**
     * @brief Analyze all FCC tasks for multi-core timing
     * @return Map of task names to multi-core WCET results
     */
    static std::map<std::string, MultiCoreWCETResult> analyzeAllFCCTasks();

    /**
     * @brief Verify all FCC timing requirements with multi-core effects
     * @param output_report_path Path to write verification report
     * @return true if all requirements met
     */
    static bool verifyFCCTimingRequirements(const std::string& output_report_path);

    /**
     * @brief Generate multi-core timing certification package
     * @param output_directory Directory for certification artifacts
     */
    static void generateCertificationPackage(const std::string& output_directory);

    /**
     * @brief Register timing requirements per DO-178C
     * @param analyzer Multi-core timing analyzer
     */
    static void registerTimingRequirements(MultiCoreTimingAnalyzer& analyzer);

    /**
     * @brief Configure analyzer for typical FCC dual-core setup
     * @param analyzer Analyzer to configure
     */
    static void configureForFCCDualCore(MultiCoreTimingAnalyzer& analyzer);

    /**
     * @brief Validate CAST-32A compliance objectives
     * @param analyzer Analyzer with completed analysis
     * @return List of unmet CAST-32A objectives
     */
    static std::vector<std::string> validateCAST32ACompliance(
        const MultiCoreTimingAnalyzer& analyzer);
};

} // namespace performance
} // namespace autopilot

#endif // MULTICORE_TIMING_ANALYSIS_H
