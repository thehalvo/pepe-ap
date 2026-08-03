#ifndef CACHE_TIMING_WCET_ANALYZER_H
#define CACHE_TIMING_WCET_ANALYZER_H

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
#include "cache_wcet_analysis.h"
#include "wcet_analysis_tools.h"
#include "ap_types.h"

namespace autopilot {
namespace performance {

/**
 * @brief Development Assurance Level for cache timing analysis
 *
 * Per DO-178C requirements, cache timing analysis rigor depends on DAL.
 * DAL A requires complete path coverage with proven cache timing bounds.
 */
enum class CacheAnalysisDAL {
    DAL_A,  // Most rigorous: all paths, formal proof required
    DAL_B,  // High rigor: decision coverage with cache state
    DAL_C,  // Moderate: statement coverage with cache estimates
    DAL_D,  // Low: basic cache timing analysis
    DAL_E   // Minimal: no cache timing analysis required
};

/**
 * @brief Cache timing contribution type
 */
enum class CacheTimingContribution {
    INSTRUCTION_FETCH,      // I-cache access for instruction fetch
    DATA_READ,              // D-cache read access
    DATA_WRITE,             // D-cache write access (write-through or write-back)
    WRITE_BUFFER_DRAIN,     // Write buffer drain on barrier or conflict
    CACHE_LINE_FILL,        // Full cache line fill from memory
    PREFETCH_OVERHEAD,      // Hardware prefetcher timing impact
    TLB_MISS_PENALTY,       // TLB miss page table walk
    COHERENCE_TRAFFIC,      // Multi-core cache coherence overhead
    BUS_CONTENTION          // Memory bus contention delay
};

/**
 * @brief Memory access classification for WCET analysis
 */
enum class MemoryAccessClassification {
    ALWAYS_HIT,             // Guaranteed cache hit (proven)
    ALWAYS_MISS,            // Guaranteed cache miss (proven)
    FIRST_MISS,             // First access miss, subsequent hits
    PERSISTENT,             // Remains in cache across loop iterations
    NON_PERSISTENT,         // May be evicted within analysis scope
    UNKNOWN                 // Cannot be statically classified
};

/**
 * @brief Cache timing bound for a single memory access
 */
struct CacheAccessTimingBound {
    uintptr_t address;
    size_t access_size;
    bool is_read;

    MemoryAccessClassification classification;

    std::chrono::microseconds best_case_time;   // BCET contribution
    std::chrono::microseconds worst_case_time;  // WCET contribution

    CacheTimingContribution primary_contribution;
    std::vector<CacheTimingContribution> secondary_contributions;

    std::string proof_annotation;  // Formal proof or analysis justification
    double confidence_level;       // 0.0 to 1.0, 1.0 = formally proven
};

/**
 * @brief Path-specific cache timing analysis result
 */
struct PathCacheTimingResult {
    std::string path_id;
    std::vector<std::string> basic_blocks;

    // Timing bounds
    std::chrono::microseconds cache_wcet_contribution;
    std::chrono::microseconds cache_bcet_contribution;
    std::chrono::microseconds cache_average_contribution;

    // Cache state analysis
    size_t total_accesses;
    size_t guaranteed_hits;
    size_t guaranteed_misses;
    size_t unclassified_accesses;

    // Per-cache level breakdown
    std::map<CacheType, std::chrono::microseconds> per_level_wcet;
    std::map<CacheType, double> per_level_hit_rate;

    // Access classification breakdown
    std::map<MemoryAccessClassification, size_t> classification_counts;

    // Detailed timing per access
    std::vector<CacheAccessTimingBound> access_timing_bounds;

    // Analysis metadata
    bool is_worst_case_path;
    double analysis_confidence;
    std::string analysis_method;
};

/**
 * @brief Cache Related Preemption Delay (CRPD) analysis result
 */
struct CRPDAnalysisResult {
    std::string preempted_task;
    std::string preempting_task;

    // CRPD bounds
    std::chrono::microseconds crpd_upper_bound;    // Worst case CRPD
    std::chrono::microseconds crpd_lower_bound;    // Best case CRPD
    std::chrono::microseconds crpd_typical;        // Expected CRPD

    // Useful Cache Block (UCB) analysis
    size_t ucb_count;                              // Cache blocks useful to preempted task
    std::set<uintptr_t> ucb_addresses;            // Addresses of UCBs

    // Evicting Cache Block (ECB) analysis
    size_t ecb_count;                              // Cache blocks evicted by preempting task
    std::set<uintptr_t> ecb_addresses;            // Addresses of ECBs

    // Resilience Useful Cache Block (RUCB) analysis
    size_t rucb_count;                             // UCBs that survive preemption

    // Per-preemption-point analysis
    std::map<std::string, std::chrono::microseconds> per_point_crpd;

    // Multi-level cache CRPD
    std::map<CacheType, std::chrono::microseconds> per_level_crpd;

    // Analysis confidence
    double analysis_confidence;
    std::string analysis_method;
};

/**
 * @brief Task cache timing profile
 */
struct TaskCacheTimingProfile {
    std::string task_name;
    std::chrono::microseconds period;
    std::chrono::microseconds deadline;

    // Cache timing bounds for the task
    std::chrono::microseconds cache_wcet_contribution;
    std::chrono::microseconds cache_bcet_contribution;

    // Working set analysis
    size_t instruction_working_set_bytes;
    size_t data_working_set_bytes;
    size_t total_working_set_bytes;

    // Cache footprint
    std::map<CacheType, size_t> per_level_footprint;

    // Preemption analysis
    std::map<std::string, CRPDAnalysisResult> crpd_by_preempting_task;
    std::chrono::microseconds max_crpd;

    // Path analysis results
    std::vector<PathCacheTimingResult> path_results;
    std::string worst_case_path_id;

    // Schedulability
    bool meets_timing_with_cache;
    double cache_timing_margin;  // (deadline - wcet_with_cache) / deadline
};

/**
 * @brief Cache timing certification evidence
 */
struct CacheTimingCertificationEvidence {
    std::string requirement_id;
    std::string requirement_text;
    CacheAnalysisDAL dal;

    // Analysis results
    std::chrono::microseconds proven_cache_wcet_bound;
    std::chrono::microseconds measured_cache_wcet_max;
    double safety_margin;  // proven_bound / measured_max

    // Coverage
    size_t total_paths_analyzed;
    size_t paths_with_proven_bounds;
    double path_coverage_percentage;

    // Assumptions
    std::vector<std::string> analysis_assumptions;

    // Verification status
    bool requirement_verified;
    std::string verification_method;
    std::string verification_date;
    std::string verifier_tool_version;

    // Traceability
    std::vector<std::string> traced_requirements;
    std::vector<std::string> traced_test_cases;
};

/**
 * @brief Multi-core cache interference analysis result
 */
struct MultiCoreCacheInterference {
    size_t num_cores;

    // Shared cache contention
    struct SharedCacheContention {
        CacheType cache_level;
        std::chrono::microseconds max_contention_delay;
        std::chrono::microseconds avg_contention_delay;
        double contention_probability;
        std::vector<std::string> contending_tasks;
    };
    std::vector<SharedCacheContention> shared_cache_contention;

    // Memory bus contention
    std::chrono::microseconds max_bus_contention;
    double bus_utilization;

    // Cache coherence overhead
    std::chrono::microseconds max_coherence_delay;
    size_t invalidation_count;

    // Total multi-core overhead
    std::chrono::microseconds total_multicore_wcet_overhead;
};

/**
 * @brief Configuration for cache timing WCET analysis
 */
struct CacheTimingAnalysisConfig {
    CacheAnalysisDAL target_dal;

    // Analysis method selection
    bool use_abstract_interpretation;
    bool use_persistence_analysis;
    bool use_must_analysis;
    bool use_may_analysis;

    // Precision vs. performance tradeoffs
    bool path_sensitive_analysis;       // Analyze each path separately
    bool context_sensitive_analysis;    // Track call context
    bool loop_aware_analysis;           // Special handling for loops
    size_t max_loop_unrolling;          // Max iterations to unroll for analysis

    // Multi-core analysis
    bool analyze_multicore_interference;
    size_t num_cores;

    // CRPD analysis
    bool compute_crpd;
    std::vector<std::string> potential_preempting_tasks;

    // Safety margins
    double wcet_safety_factor;          // Multiply WCET by this factor
    double unknown_access_penalty;       // Penalty factor for unclassified accesses

    // Cache configuration
    std::vector<CacheConfiguration> cache_hierarchy;

    // Output options
    bool generate_certification_evidence;
    bool generate_detailed_traces;
    std::string output_directory;
};

/**
 * @brief Cache Timing WCET Analyzer
 *
 * Dedicated cache timing analysis framework for WCET calculations.
 * Provides formal analysis of cache effects on worst-case execution time
 * per DO-178C requirements DR-FCC-04 and CR-PT-05.
 *
 * Key features:
 * - Path-sensitive cache timing bounds
 * - Cache Related Preemption Delay (CRPD) analysis
 * - Multi-level cache hierarchy analysis
 * - Multi-core cache interference analysis
 * - DO-178C certification evidence generation
 */
class CacheTimingWCETAnalyzer {
public:
    CacheTimingWCETAnalyzer();
    ~CacheTimingWCETAnalyzer();

    // Prevent copying
    CacheTimingWCETAnalyzer(const CacheTimingWCETAnalyzer&) = delete;
    CacheTimingWCETAnalyzer& operator=(const CacheTimingWCETAnalyzer&) = delete;

    /**
     * @brief Configure the analyzer
     * @param config Analysis configuration
     */
    void configure(const CacheTimingAnalysisConfig& config);

    /**
     * @brief Get current configuration
     * @return Current configuration
     */
    CacheTimingAnalysisConfig getConfiguration() const;

    /**
     * @brief Set cache hierarchy configuration
     * @param hierarchy Cache hierarchy from L1 to last level
     */
    void setCacheHierarchy(const std::vector<CacheConfiguration>& hierarchy);

    // =========================================================================
    // Core Analysis Methods
    // =========================================================================

    /**
     * @brief Analyze cache timing for a function
     * @param function_name Function to analyze
     * @param code_model Code structure model from WCET tools
     * @param memory_trace Memory access trace
     * @return Task cache timing profile
     */
    TaskCacheTimingProfile analyzeFunction(
        const std::string& function_name,
        const ap::WCETAnalysisTools::CodeStructureModel& code_model,
        const std::vector<MemoryAccessPattern>& memory_trace);

    /**
     * @brief Analyze cache timing for a specific execution path
     * @param path_id Path identifier
     * @param basic_blocks Basic blocks in the path
     * @param memory_accesses Memory accesses along the path
     * @return Path-specific cache timing result
     */
    PathCacheTimingResult analyzePath(
        const std::string& path_id,
        const std::vector<std::string>& basic_blocks,
        const std::vector<MemoryAccessPattern>& memory_accesses);

    /**
     * @brief Classify a memory access for WCET analysis
     * @param access Memory access to classify
     * @param preceding_accesses Accesses that occurred before this one
     * @return Timing bound for the access
     */
    CacheAccessTimingBound classifyAccess(
        const MemoryAccessPattern& access,
        const std::vector<MemoryAccessPattern>& preceding_accesses);

    /**
     * @brief Compute total cache timing contribution to WCET
     * @param path_results Results from path analysis
     * @return Total cache WCET contribution in nanoseconds
     */
    std::chrono::microseconds computeCacheWCETContribution(
        const std::vector<PathCacheTimingResult>& path_results);

    // =========================================================================
    // CRPD Analysis
    // =========================================================================

    /**
     * @brief Compute Cache Related Preemption Delay
     * @param preempted_task Task being preempted
     * @param preempting_task Task causing preemption
     * @param preempted_trace Memory trace of preempted task
     * @param preempting_trace Memory trace of preempting task
     * @return CRPD analysis result
     */
    CRPDAnalysisResult computeCRPD(
        const std::string& preempted_task,
        const std::string& preempting_task,
        const std::vector<MemoryAccessPattern>& preempted_trace,
        const std::vector<MemoryAccessPattern>& preempting_trace);

    /**
     * @brief Compute Useful Cache Blocks (UCB) for a task
     * @param task_name Task name
     * @param memory_trace Memory trace
     * @return Set of addresses that are useful cache blocks
     */
    std::set<uintptr_t> computeUsefulCacheBlocks(
        const std::string& task_name,
        const std::vector<MemoryAccessPattern>& memory_trace);

    /**
     * @brief Compute Evicting Cache Blocks (ECB) for a task
     * @param task_name Task name
     * @param memory_trace Memory trace
     * @return Set of addresses that would evict other tasks' blocks
     */
    std::set<uintptr_t> computeEvictingCacheBlocks(
        const std::string& task_name,
        const std::vector<MemoryAccessPattern>& memory_trace);

    /**
     * @brief Compute maximum CRPD for a task
     * @param task_profile Task cache timing profile
     * @return Maximum CRPD across all potential preempting tasks
     */
    std::chrono::microseconds computeMaxCRPD(
        const TaskCacheTimingProfile& task_profile);

    // =========================================================================
    // Multi-Core Analysis
    // =========================================================================

    /**
     * @brief Analyze multi-core cache interference
     * @param task_profiles Profiles of all tasks in the system
     * @return Multi-core interference analysis result
     */
    MultiCoreCacheInterference analyzeMultiCoreInterference(
        const std::vector<TaskCacheTimingProfile>& task_profiles);

    /**
     * @brief Compute shared cache contention delay
     * @param task_name Task being analyzed
     * @param contending_tasks Tasks that may contend for shared cache
     * @return Maximum contention delay
     */
    std::chrono::microseconds computeSharedCacheContention(
        const std::string& task_name,
        const std::vector<std::string>& contending_tasks);

    // =========================================================================
    // Loop Analysis
    // =========================================================================

    /**
     * @brief Analyze cache behavior within a loop
     * @param loop_id Loop identifier
     * @param loop_accesses Memory accesses within the loop
     * @param iteration_count Known or estimated iteration count
     * @return Cache timing for the loop
     */
    struct LoopCacheTimingResult {
        std::string loop_id;
        uint32_t iteration_count;

        // First iteration (cold cache)
        std::chrono::microseconds first_iteration_cache_time;
        size_t first_iteration_misses;

        // Steady state (warm cache)
        std::chrono::microseconds steady_state_cache_time;
        size_t steady_state_misses_per_iteration;

        // Total loop cache timing
        std::chrono::microseconds total_cache_wcet;

        // Working set analysis
        size_t loop_working_set_bytes;
        bool fits_in_l1;
        bool fits_in_l2;

        // Persistence analysis
        double persistence_ratio;  // Fraction of blocks that persist across iterations
    };

    LoopCacheTimingResult analyzeLoop(
        const std::string& loop_id,
        const std::vector<MemoryAccessPattern>& loop_accesses,
        uint32_t iteration_count);

    // =========================================================================
    // Abstract Interpretation
    // =========================================================================

    /**
     * @brief Perform must analysis for cache state
     *
     * Must analysis provides under-approximation: addresses guaranteed to be in cache.
     * Used for BCET and proving cache hits.
     *
     * @param access_sequence Sequence of memory accesses
     * @return Set of addresses that MUST be in cache at each point
     */
    std::map<size_t, std::set<uintptr_t>> performMustAnalysis(
        const std::vector<MemoryAccessPattern>& access_sequence);

    /**
     * @brief Perform may analysis for cache state
     *
     * May analysis provides over-approximation: addresses possibly in cache.
     * Used for WCET and proving cache misses.
     *
     * @param access_sequence Sequence of memory accesses
     * @return Set of addresses that MAY be in cache at each point
     */
    std::map<size_t, std::set<uintptr_t>> performMayAnalysis(
        const std::vector<MemoryAccessPattern>& access_sequence);

    /**
     * @brief Perform persistence analysis
     *
     * Determines which cache blocks persist across loop iterations or function calls.
     *
     * @param scope_id Scope identifier (loop or function)
     * @param access_sequence Memory accesses within scope
     * @return Set of addresses that persist in cache within the scope
     */
    std::set<uintptr_t> performPersistenceAnalysis(
        const std::string& scope_id,
        const std::vector<MemoryAccessPattern>& access_sequence);

    // =========================================================================
    // Certification Evidence Generation
    // =========================================================================

    /**
     * @brief Generate certification evidence for cache timing analysis
     * @param requirement_id Requirement being verified
     * @param function_name Function analyzed
     * @param profile Analysis profile
     * @return Certification evidence
     */
    CacheTimingCertificationEvidence generateCertificationEvidence(
        const std::string& requirement_id,
        const std::string& function_name,
        const TaskCacheTimingProfile& profile);

    /**
     * @brief Generate DO-178C compliance report for cache timing
     * @param output_path Path to write report
     * @param evidence All certification evidence
     */
    void generateDO178CReport(
        const std::string& output_path,
        const std::vector<CacheTimingCertificationEvidence>& evidence);

    /**
     * @brief Generate JSON certification report
     * @param output_path Path to write report
     * @param profile Task profile
     * @param evidence Certification evidence
     * @return JSON string
     */
    std::string generateJSONReport(
        const std::string& output_path,
        const TaskCacheTimingProfile& profile,
        const CacheTimingCertificationEvidence& evidence);

    // =========================================================================
    // Requirement Verification
    // =========================================================================

    /**
     * @brief Verify cache timing against FCC cycle time requirement
     *
     * Per PR-FCC-01: The system shall complete each FCC iteration cycle
     * within 20 ms under all operating conditions.
     *
     * @param fcc_profile FCC task cache timing profile
     * @return Verification result with evidence
     */
    struct FCCTimingVerificationResult {
        bool requirement_met;
        std::chrono::microseconds cache_contribution;
        std::chrono::microseconds available_cache_budget;
        double margin_percentage;
        std::string evidence_summary;
    };

    FCCTimingVerificationResult verifyFCCCycleTime(
        const TaskCacheTimingProfile& fcc_profile);

    /**
     * @brief Verify cache timing against sensor pipeline latency
     *
     * Per PR-SIF-04: End-to-end sensor pipeline latency < 50 ms.
     *
     * @param pipeline_stages Cache profiles for each pipeline stage
     * @return Verification result
     */
    FCCTimingVerificationResult verifySensorPipelineLatency(
        const std::vector<TaskCacheTimingProfile>& pipeline_stages);

    /**
     * @brief Verify cache timing for envelope protection response
     *
     * Per PR-FEP-01: Detect envelope exceedance and initiate override within 200 ms.
     *
     * @param fep_profile FEP task cache timing profile
     * @return Verification result
     */
    FCCTimingVerificationResult verifyFEPResponseTime(
        const TaskCacheTimingProfile& fep_profile);

    // =========================================================================
    // Integration with Existing Tools
    // =========================================================================

    /**
     * @brief Integrate cache timing with main WCET analysis
     * @param wcet_tools Reference to WCET analysis tools
     */
    void integrateWithWCETTools(ap::WCETAnalysisTools& wcet_tools);

    /**
     * @brief Get cache timing bounds for a function
     * @param function_name Function name
     * @return Pair of (BCET, WCET) cache timing contributions
     */
    std::pair<std::chrono::microseconds, std::chrono::microseconds>
    getCacheTimingBounds(const std::string& function_name);

    /**
     * @brief Add cache timing to existing WCET result
     * @param wcet_result Existing WCET result
     * @param cache_profile Cache timing profile
     * @return Updated WCET result with cache timing
     */
    ap::WCETAnalysisTools::WCETResult addCacheTimingToWCET(
        const ap::WCETAnalysisTools::WCETResult& wcet_result,
        const TaskCacheTimingProfile& cache_profile);

private:
    struct Impl;
    struct AccessHistory;
    std::unique_ptr<Impl> impl_;

    // Internal analysis helpers
    CacheAccessTimingBound classifyAccess(
        const MemoryAccessPattern& access,
        AccessHistory& history);

    CacheAccessTimingBound buildAccessTimingBound(
        const MemoryAccessPattern& access,
        const CacheConfiguration* l1_cache,
        bool previously_accessed,
        size_t last_access_distance,
        size_t conflicts_in_set) const;

    std::chrono::microseconds computeAccessTiming(
        const MemoryAccessPattern& access,
        MemoryAccessClassification classification) const;

    size_t computeCacheSetIndex(
        uintptr_t address,
        const CacheConfiguration& config) const;

    uintptr_t computeCacheTag(
        uintptr_t address,
        const CacheConfiguration& config) const;

    bool isInMustSet(
        uintptr_t address,
        const std::set<uintptr_t>& must_set) const;

    bool isInMaySet(
        uintptr_t address,
        const std::set<uintptr_t>& may_set) const;

    void updateCacheAbstractState(
        std::set<uintptr_t>& cache_set,
        uintptr_t new_address,
        const CacheConfiguration& config);

    std::chrono::microseconds computeWriteBufferDelay(
        const std::vector<MemoryAccessPattern>& write_sequence) const;

    std::chrono::microseconds computeTLBMissPenalty(
        const std::vector<MemoryAccessPattern>& access_sequence) const;
};

/**
 * @brief Factory for creating cache timing analyzers with preset configurations
 */
class CacheTimingAnalyzerFactory {
public:
    /**
     * @brief Create analyzer for DAL A (most rigorous)
     * @param cache_hierarchy Cache hierarchy configuration
     * @return Configured analyzer
     */
    static std::unique_ptr<CacheTimingWCETAnalyzer> createDALAAnalyzer(
        const std::vector<CacheConfiguration>& cache_hierarchy);

    /**
     * @brief Create analyzer for DAL B
     * @param cache_hierarchy Cache hierarchy configuration
     * @return Configured analyzer
     */
    static std::unique_ptr<CacheTimingWCETAnalyzer> createDALBAnalyzer(
        const std::vector<CacheConfiguration>& cache_hierarchy);

    /**
     * @brief Create analyzer for FCC timing verification
     * @param cache_hierarchy Cache hierarchy configuration
     * @return Configured analyzer
     */
    static std::unique_ptr<CacheTimingWCETAnalyzer> createFCCAnalyzer(
        const std::vector<CacheConfiguration>& cache_hierarchy);

    /**
     * @brief Create analyzer with typical ARM Cortex-R cache configuration
     * @return Configured analyzer
     */
    static std::unique_ptr<CacheTimingWCETAnalyzer> createARMCortexRAnalyzer();

    /**
     * @brief Create analyzer with typical PowerPC e500 cache configuration
     * @return Configured analyzer
     */
    static std::unique_ptr<CacheTimingWCETAnalyzer> createPowerPCe500Analyzer();
};

/**
 * @brief Autopilot cache timing analysis utilities
 */
class AutopilotCacheTimingAnalysis {
public:
    /**
     * @brief Analyze all FCC tasks for cache timing
     * @return Map of task names to cache timing profiles
     */
    static std::map<std::string, TaskCacheTimingProfile> analyzeAllFCCTasks();

    /**
     * @brief Verify all FCC timing requirements with cache effects
     * @param output_report_path Path to write verification report
     * @return true if all requirements met
     */
    static bool verifyFCCTimingRequirements(const std::string& output_report_path);

    /**
     * @brief Generate cache timing certification package
     * @param output_directory Directory for certification artifacts
     */
    static void generateCertificationPackage(const std::string& output_directory);

    /**
     * @brief Register cache timing requirements per DO-178C
     * @param analyzer Cache timing analyzer
     */
    static void registerTimingRequirements(CacheTimingWCETAnalyzer& analyzer);
};

} // namespace performance
} // namespace autopilot

#endif // CACHE_TIMING_WCET_ANALYZER_H
