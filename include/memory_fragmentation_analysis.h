#ifndef MEMORY_FRAGMENTATION_ANALYSIS_H
#define MEMORY_FRAGMENTATION_ANALYSIS_H

#include <cstdint>
#include <vector>
#include <map>
#include <string>
#include <chrono>
#include <memory>
#include <functional>
#include <array>

namespace autopilot {
namespace performance {

enum class MemoryType {
    HEAP,
    STACK,
    STATIC,
    DMA,
    SHARED
};

enum class AllocationPattern {
    FIXED_SIZE,
    VARIABLE_SIZE,
    POWER_OF_TWO,
    POOL_BASED,
    BUDDY_SYSTEM
};

enum class FragmentationType {
    INTERNAL,      // Wasted space within allocated blocks
    EXTERNAL,      // Free space too small to be useful
    TEMPORAL,      // Fragmentation over time
    SPATIAL        // Non-contiguous allocations
};

struct MemoryBlock {
    uintptr_t address;
    size_t size;
    bool is_free;
    std::chrono::steady_clock::time_point allocation_time;
    std::chrono::steady_clock::time_point last_access_time;
    std::string owner;
    uint32_t allocation_id;
};

struct FragmentationMetrics {
    double fragmentation_ratio;          // 0.0 to 1.0
    size_t largest_free_block;
    size_t total_free_memory;
    size_t total_allocated_memory;
    size_t number_of_fragments;
    size_t wasted_memory;               // Internal fragmentation
    double allocation_efficiency;        // Useful memory / total memory
    std::chrono::milliseconds avg_allocation_age;
};

struct AllocationRequest {
    size_t size;
    std::chrono::steady_clock::time_point timestamp;
    bool succeeded;
    std::chrono::microseconds allocation_time;
    uintptr_t allocated_address;
};

struct LongDurationAnalysis {
    std::chrono::hours flight_duration;
    std::vector<FragmentationMetrics> hourly_metrics;
    double peak_fragmentation;
    std::chrono::hours time_to_peak;
    double fragmentation_growth_rate;    // Per hour
    size_t failed_allocations;
    std::chrono::hours estimated_time_to_failure;
};

class MemoryFragmentationAnalyzer {
public:
    MemoryFragmentationAnalyzer();
    ~MemoryFragmentationAnalyzer();

    // Configuration
    void setMemoryPoolSize(MemoryType type, size_t size_bytes);
    void setAllocationPattern(AllocationPattern pattern);
    void setFlightProfile(std::chrono::hours duration);
    
    // Memory tracking
    void trackAllocation(const MemoryBlock& block);
    void trackDeallocation(uintptr_t address);
    void trackAllocationRequest(const AllocationRequest& request);
    
    // Real-time analysis
    FragmentationMetrics analyzeCurrentFragmentation(MemoryType type) const;
    double computeFragmentationIndex() const;
    size_t computeLargestAllocatable(MemoryType type) const;
    
    // Long-duration flight analysis
    LongDurationAnalysis analyzeLongDurationEffects() const;
    std::chrono::hours predictTimeToExhaustion() const;
    double predictFragmentationAtTime(std::chrono::hours flight_time) const;
    
    // Fragmentation patterns
    std::map<size_t, uint32_t> analyzeAllocationSizeDistribution() const;
    std::vector<std::pair<size_t, double>> identifyFragmentationHotspots() const;
    std::vector<MemoryBlock> findMemoryLeaks() const;
    
    // Mitigation strategies
    struct DefragmentationPlan {
        std::vector<std::pair<uintptr_t, uintptr_t>> relocations; // from -> to
        std::chrono::microseconds estimated_duration;
        size_t memory_recovered;
        double fragmentation_improvement;
        bool is_safe_during_flight;
    };
    
    DefragmentationPlan planDefragmentation() const;
    bool canSafelyDefragment() const;
    std::chrono::microseconds estimateDefragmentationTime() const;
    
    // Allocation strategies optimization
    struct AllocationStrategy {
        AllocationPattern pattern;
        std::map<std::string, double> parameters;
        double predicted_fragmentation;
        double allocation_overhead;
    };
    
    AllocationStrategy recommendOptimalStrategy() const;
    double evaluateStrategyEffectiveness(const AllocationStrategy& strategy) const;
    
    // DO-178C certification support
    struct CertificationReport {
        FragmentationMetrics worst_case_metrics;
        LongDurationAnalysis long_duration_analysis;
        std::vector<std::string> violations;
        std::map<std::string, double> safety_margins;
        bool meets_do178c_memory_requirements;
        std::chrono::hours certified_flight_duration;
    };
    
    CertificationReport generateCertificationReport() const;
    bool validateMemoryRequirements() const;
    
    // Heap walking and analysis
    struct HeapWalkResult {
        std::vector<MemoryBlock> blocks;
        size_t total_blocks;
        size_t free_blocks;
        size_t allocated_blocks;
        std::map<size_t, uint32_t> free_block_sizes;
        double average_block_size;
        double block_size_variance;
    };
    
    HeapWalkResult walkHeap(MemoryType type) const;
    std::vector<MemoryBlock> findAdjacentFreeBlocks() const;
    
    // Memory pressure simulation
    void simulateMemoryPressure(double utilization_target);
    void simulateAllocationPattern(const std::vector<size_t>& sizes, 
                                  std::chrono::milliseconds interval);
    
    // Real-time monitoring
    void enableRealTimeMonitoring(bool enable);
    std::vector<std::string> detectFragmentationAnomalies() const;
    void setFragmentationThreshold(double threshold);
    
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    
    // Analysis helpers
    double computeFragmentationRatio(const std::vector<MemoryBlock>& blocks) const;
    size_t computeInternalFragmentation(const std::vector<MemoryBlock>& blocks) const;
    size_t computeExternalFragmentation(const std::vector<MemoryBlock>& blocks) const;
    
    // Prediction models
    double fitFragmentationGrowthModel(const std::vector<FragmentationMetrics>& history) const;
    std::vector<double> computeFragmentationTrend() const;
    
    // Memory coalescing
    std::vector<MemoryBlock> coalesceAdjacentBlocks(const std::vector<MemoryBlock>& blocks) const;
    size_t estimateCoalescingBenefit() const;
};

// Memory pool analyzer for pool-based allocation strategies
class MemoryPoolAnalyzer {
public:
    MemoryPoolAnalyzer();
    ~MemoryPoolAnalyzer();
    
    struct PoolConfiguration {
        std::map<size_t, uint32_t> block_sizes_and_counts; // size -> count
        size_t total_memory;
        AllocationPattern pattern;
    };
    
    struct PoolMetrics {
        std::map<size_t, double> utilization_by_size;
        double overall_utilization;
        size_t wasted_memory;
        uint32_t allocation_failures;
        double fragmentation_index;
    };
    
    // Pool design optimization
    PoolConfiguration optimizePoolConfiguration(
        const std::map<size_t, uint32_t>& allocation_histogram,
        size_t available_memory) const;
    
    // Pool analysis
    PoolMetrics analyzePoolEfficiency(const PoolConfiguration& config) const;
    std::vector<size_t> recommendBlockSizes(
        const std::vector<size_t>& requested_sizes) const;
    
    // Long-duration stability
    bool isPoolStableForDuration(const PoolConfiguration& config,
                                 std::chrono::hours duration) const;
    
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Stack fragmentation analyzer
class StackFragmentationAnalyzer {
public:
    StackFragmentationAnalyzer();
    ~StackFragmentationAnalyzer();
    
    struct StackFrame {
        uintptr_t base_address;
        size_t size;
        std::string function_name;
        uint32_t call_depth;
        std::chrono::microseconds execution_time;
    };
    
    struct StackMetrics {
        size_t peak_usage;
        size_t current_usage;
        double fragmentation_ratio;
        uint32_t max_call_depth;
        size_t largest_frame;
        std::map<std::string, size_t> usage_by_function;
    };
    
    // Stack tracking
    void pushFrame(const StackFrame& frame);
    void popFrame();
    
    // Analysis
    StackMetrics analyzeStackUsage() const;
    size_t predictWorstCaseStackUsage() const;
    std::vector<std::string> identifyStackHogs() const;
    
    // Safety analysis
    bool hasStackOverflowRisk(size_t safety_margin) const;
    size_t computeStackSafetyMargin() const;
    
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace performance
} // namespace autopilot

#endif // MEMORY_FRAGMENTATION_ANALYSIS_H