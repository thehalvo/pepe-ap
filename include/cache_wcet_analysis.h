#ifndef CACHE_WCET_ANALYSIS_H
#define CACHE_WCET_ANALYSIS_H

#include <cstdint>
#include <vector>
#include <map>
#include <string>
#include <chrono>
#include <memory>
#include <functional>
#include <array>
#include <set>

namespace autopilot {
namespace performance {

enum class CacheType {
    L1_INSTRUCTION,
    L1_DATA,
    L2_UNIFIED,
    L3_UNIFIED,
    TLB_INSTRUCTION,
    TLB_DATA
};

enum class CacheReplacementPolicy {
    LRU,           // Least Recently Used
    FIFO,          // First In First Out
    PLRU,          // Pseudo-LRU
    RANDOM,        // Random replacement
    MRU,           // Most Recently Used (unusual but exists)
    CLOCK,         // Clock algorithm
    ARC            // Adaptive Replacement Cache
};

enum class CacheWritePolicy {
    WRITE_THROUGH,
    WRITE_BACK,
    WRITE_ALLOCATE,
    NO_WRITE_ALLOCATE
};

enum class CacheMissType {
    COMPULSORY,    // First access (cold miss)
    CAPACITY,      // Cache too small
    CONFLICT,      // Mapping conflict
    COHERENCE      // Multi-core coherence
};

struct CacheConfiguration {
    CacheType type;
    size_t size_bytes;
    size_t line_size_bytes;
    size_t associativity; // 1 = direct mapped, N = N-way set associative
    CacheReplacementPolicy replacement_policy;
    CacheWritePolicy write_policy;
    std::chrono::microseconds hit_latency;
    std::chrono::microseconds miss_latency;
    bool is_inclusive; // For hierarchical caches
    bool is_write_allocate;
};

struct MemoryAccessPattern {
    uintptr_t address;
    size_t size;
    bool is_read;
    std::string instruction_id;
    uint32_t loop_iteration;
    uint32_t call_context;
};

struct CacheAnalysisResult {
    std::map<CacheType, double> hit_rates;
    std::map<CacheType, uint64_t> total_hits;
    std::map<CacheType, uint64_t> total_misses;
    std::map<CacheType, std::map<CacheMissType, uint64_t>> miss_breakdown;
    std::chrono::microseconds wcet_with_cache;
    std::chrono::microseconds wcet_without_cache;
    double wcet_improvement_ratio;
    std::vector<std::string> cache_anomalies;
};

struct CacheState {
    std::vector<std::set<uintptr_t>> sets; // For set-associative caches
    std::map<uintptr_t, uint32_t> age_counters; // For LRU
    std::map<uintptr_t, bool> dirty_bits; // For write-back
    uint64_t access_counter;
};

class CacheWCETAnalyzer {
public:
    CacheWCETAnalyzer();
    ~CacheWCETAnalyzer();

    // Cache configuration
    void configureCacheHierarchy(const std::vector<CacheConfiguration>& configs);
    void setMemoryAccessTrace(const std::vector<MemoryAccessPattern>& trace);
    
    // Abstract interpretation for cache analysis
    struct AbstractCacheState {
        enum Classification {
            ALWAYS_HIT,      // Must be in cache
            ALWAYS_MISS,     // Cannot be in cache
            NOT_CLASSIFIED,  // May or may not be in cache
            FIRST_MISS       // First access is miss, then always hit
        };
        
        std::map<uintptr_t, Classification> address_classification;
        std::map<std::string, std::set<uintptr_t>> loop_carried_state;
    };
    
    AbstractCacheState performAbstractInterpretation(
        const std::vector<MemoryAccessPattern>& access_sequence) const;
    
    // Must/May analysis
    struct MustMayAnalysis {
        std::set<uintptr_t> must_cache; // Definitely in cache
        std::set<uintptr_t> may_cache;  // Possibly in cache
        std::map<uintptr_t, double> persistence_probability; // Likelihood of staying in cache
    };
    
    MustMayAnalysis analyzeCachePersistence(
        const std::vector<MemoryAccessPattern>& critical_path) const;
    
    // Cache-aware WCET analysis
    CacheAnalysisResult analyzeWCET() const;
    std::chrono::microseconds computeCacheAwareWCET(
        const std::vector<MemoryAccessPattern>& execution_path) const;
    
    // Loop analysis for cache behavior
    struct LoopCacheAnalysis {
        std::string loop_id;
        uint32_t iteration_count;
        size_t working_set_size;
        double cache_reuse_ratio;
        std::chrono::microseconds first_iteration_time;
        std::chrono::microseconds steady_state_time;
        bool fits_in_cache;
    };
    
    LoopCacheAnalysis analyzeLoopCacheBehavior(
        const std::string& loop_id,
        const std::vector<MemoryAccessPattern>& loop_accesses) const;
    
    // Multi-level cache analysis
    struct HierarchicalCacheEffect {
        std::map<CacheType, double> inclusion_benefit; // Benefit of inclusive caches
        std::map<CacheType, double> exclusion_penalty; // Penalty of exclusive caches
        std::chrono::microseconds hierarchical_miss_penalty;
        std::vector<std::pair<CacheType, CacheType>> bottleneck_pairs;
    };
    
    HierarchicalCacheEffect analyzeHierarchicalEffects() const;
    
    // Cache partitioning analysis (for real-time systems)
    struct CachePartitioningScheme {
        std::map<std::string, size_t> task_cache_allocation; // Task -> cache size
        std::map<std::string, uint32_t> task_way_allocation; // Task -> ways
        double overall_utilization;
        bool meets_timing_requirements;
    };
    
    CachePartitioningScheme optimizeCachePartitioning(
        const std::map<std::string, std::vector<MemoryAccessPattern>>& task_traces,
        const std::map<std::string, std::chrono::microseconds>& task_deadlines) const;
    
    // Cache-related preemption delay
    std::chrono::microseconds computeCacheRelatedPreemptionDelay(
        const std::string& preempted_task,
        const std::string& preempting_task) const;
    
    // Timing anomalies detection
    struct TimingAnomaly {
        enum Type {
            DOMINO_EFFECT,      // Cache miss causes more misses
            AMPLIFICATION,      // Small change causes large timing change
            UNBOUNDED_EFFECT,   // Effect propagates indefinitely
            SCHEDULING_ANOMALY  // Cache behavior affects scheduling
        };
        
        Type type;
        std::string description;
        std::chrono::microseconds timing_impact;
        std::vector<uintptr_t> affected_addresses;
    };
    
    std::vector<TimingAnomaly> detectTimingAnomalies() const;
    
    // Cache simulation for validation
    void simulateCacheAccess(const MemoryAccessPattern& access);
    CacheState getCacheState(CacheType type) const;
    void resetCacheSimulation();
    
    // DO-178C cache analysis requirements
    struct CacheCertificationReport {
        CacheAnalysisResult analysis_results;
        std::vector<TimingAnomaly> detected_anomalies;
        MustMayAnalysis persistence_analysis;
        double worst_case_hit_rate;
        std::chrono::microseconds pessimistic_wcet;
        std::map<std::string, double> safety_margins;
        bool meets_predictability_requirements;
        std::vector<std::string> certification_issues;
    };
    
    CacheCertificationReport generateCertificationReport() const;
    
    // Advanced cache effects
    struct AdvancedCacheEffects {
        // Prefetching impact
        double prefetch_accuracy;
        std::chrono::microseconds prefetch_benefit;
        std::chrono::microseconds prefetch_pollution_penalty;
        
        // Write buffer effects
        uint32_t write_buffer_stalls;
        std::chrono::microseconds write_buffer_delay;
        
        // Bus contention
        double bus_utilization;
        std::chrono::microseconds bus_contention_delay;
        
        // TLB effects
        double tlb_hit_rate;
        std::chrono::microseconds tlb_miss_penalty;
    };
    
    AdvancedCacheEffects analyzeAdvancedEffects() const;
    
    // Cache optimization recommendations
    struct CacheOptimizationAdvice {
        std::vector<std::string> code_restructuring_suggestions;
        std::map<uintptr_t, size_t> padding_recommendations; // Address -> padding size
        std::vector<std::pair<std::string, std::string>> loop_fusion_candidates;
        std::vector<std::string> prefetch_insertion_points;
        double expected_improvement;
    };
    
    CacheOptimizationAdvice recommendOptimizations() const;
    
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    
    // Cache modeling helpers
    size_t calculateSetIndex(uintptr_t address, const CacheConfiguration& config) const;
    uintptr_t calculateTag(uintptr_t address, const CacheConfiguration& config) const;
    bool isAddressInCache(uintptr_t address, const CacheState& state, 
                         const CacheConfiguration& config) const;
    
    // Abstract interpretation helpers
    void updateAbstractState(AbstractCacheState& state, 
                           const MemoryAccessPattern& access) const;
    AbstractCacheState::Classification classifyAccess(
        uintptr_t address, 
        const AbstractCacheState& state) const;
    
    // WCET calculation helpers
    std::chrono::microseconds calculateAccessTime(
        const MemoryAccessPattern& access,
        const AbstractCacheState& cache_state) const;
    
    // Cache simulation helpers
    void evictCacheLine(CacheState& state, size_t set_index, 
                       const CacheConfiguration& config);
    void updateCacheLine(CacheState& state, uintptr_t address, 
                        const CacheConfiguration& config);
};

// Specialized analyzer for instruction cache
class InstructionCacheAnalyzer {
public:
    InstructionCacheAnalyzer();
    ~InstructionCacheAnalyzer();
    
    struct InstructionBlock {
        uintptr_t start_address;
        size_t size;
        std::string function_name;
        bool is_loop_body;
        uint32_t execution_count;
    };
    
    struct ICacheAnalysis {
        std::map<std::string, double> function_hit_rates;
        std::set<std::string> cache_conflicting_functions;
        std::vector<InstructionBlock> hot_blocks;
        std::chrono::microseconds total_fetch_time;
        double spatial_locality_score;
        double temporal_locality_score;
    };
    
    // Control flow analysis
    void setControlFlowGraph(const std::map<std::string, std::vector<InstructionBlock>>& cfg);
    
    // Analyze instruction cache behavior
    ICacheAnalysis analyzeInstructionCache(
        const std::vector<std::string>& execution_trace) const;
    
    // Path-specific analysis
    std::chrono::microseconds computePathICacheCost(
        const std::vector<std::string>& function_sequence) const;
    
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Specialized analyzer for data cache
class DataCacheAnalyzer {
public:
    DataCacheAnalyzer();
    ~DataCacheAnalyzer();
    
    struct DataStructure {
        std::string name;
        uintptr_t base_address;
        size_t size;
        size_t element_size;
        std::string access_pattern; // "sequential", "strided", "random"
    };
    
    struct DCacheAnalysis {
        std::map<std::string, double> structure_hit_rates;
        std::map<std::string, size_t> working_set_sizes;
        std::vector<std::pair<std::string, std::string>> aliasing_pairs;
        std::chrono::microseconds total_access_time;
        double cache_pollution_factor;
    };
    
    // Data structure registration
    void registerDataStructure(const DataStructure& structure);
    
    // Analyze data cache behavior
    DCacheAnalysis analyzeDataCache(
        const std::vector<MemoryAccessPattern>& data_accesses) const;
    
    // Array padding analysis
    std::map<std::string, size_t> computeOptimalPadding() const;
    
    // Cache-conscious data layout
    std::vector<std::string> recommendDataLayout() const;
    
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace performance
} // namespace autopilot

#endif // CACHE_WCET_ANALYSIS_H