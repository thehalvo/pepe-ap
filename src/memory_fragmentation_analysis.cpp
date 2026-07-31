#include "memory_fragmentation_analysis.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <limits>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <sstream>
#include <random>
#include <queue>

namespace autopilot {
namespace performance {

// MemoryFragmentationAnalyzer implementation
struct MemoryFragmentationAnalyzer::Impl {
    std::map<MemoryType, size_t> memory_pool_sizes;
    std::map<MemoryType, std::vector<MemoryBlock>> memory_blocks;
    std::vector<AllocationRequest> allocation_history;
    AllocationPattern allocation_pattern = AllocationPattern::FIXED_SIZE;
    std::chrono::hours flight_duration{12}; // Default 12-hour flight
    
    // Real-time monitoring
    bool real_time_monitoring_enabled = false;
    double fragmentation_threshold = 0.7; // 70% fragmentation warning
    std::vector<FragmentationMetrics> fragmentation_history;
    
    // Simulation state
    std::mt19937 rng{std::random_device{}()};
    std::chrono::steady_clock::time_point simulation_start_time;
};

MemoryFragmentationAnalyzer::MemoryFragmentationAnalyzer() 
    : impl_(std::make_unique<Impl>()) {
    impl_->simulation_start_time = std::chrono::steady_clock::now();
}

MemoryFragmentationAnalyzer::~MemoryFragmentationAnalyzer() = default;

void MemoryFragmentationAnalyzer::setMemoryPoolSize(MemoryType type, size_t size_bytes) {
    impl_->memory_pool_sizes[type] = size_bytes;
    
    // Initialize memory pool with one large free block
    MemoryBlock initial_block;
    initial_block.address = 0x10000000; // Base address for simulation
    initial_block.size = size_bytes;
    initial_block.is_free = true;
    initial_block.allocation_time = std::chrono::steady_clock::now();
    initial_block.owner = "system";
    initial_block.allocation_id = 0;
    
    impl_->memory_blocks[type] = {initial_block};
}

void MemoryFragmentationAnalyzer::setAllocationPattern(AllocationPattern pattern) {
    impl_->allocation_pattern = pattern;
}

void MemoryFragmentationAnalyzer::setFlightProfile(std::chrono::hours duration) {
    impl_->flight_duration = duration;
}

void MemoryFragmentationAnalyzer::trackAllocation(const MemoryBlock& block) {
    // Find the memory type this block belongs to
    for (auto& [type, blocks] : impl_->memory_blocks) {
        // Find and split the free block
        for (auto& existing : blocks) {
            if (existing.is_free && existing.address <= block.address &&
                (existing.address + existing.size) >= (block.address + block.size)) {
                
                // Split the free block
                std::vector<MemoryBlock> new_blocks;
                
                // Before allocated block
                if (existing.address < block.address) {
                    MemoryBlock before;
                    before.address = existing.address;
                    before.size = block.address - existing.address;
                    before.is_free = true;
                    before.allocation_time = existing.allocation_time;
                    before.owner = "system";
                    new_blocks.push_back(before);
                }
                
                // Allocated block
                new_blocks.push_back(block);
                
                // After allocated block
                if ((block.address + block.size) < (existing.address + existing.size)) {
                    MemoryBlock after;
                    after.address = block.address + block.size;
                    after.size = (existing.address + existing.size) - (block.address + block.size);
                    after.is_free = true;
                    after.allocation_time = existing.allocation_time;
                    after.owner = "system";
                    new_blocks.push_back(after);
                }
                
                // Replace the original block with new blocks
                auto it = std::find_if(blocks.begin(), blocks.end(),
                    [&existing](const MemoryBlock& b) {
                        return b.address == existing.address;
                    });
                
                if (it != blocks.end()) {
                    it = blocks.erase(it);
                    blocks.insert(it, new_blocks.begin(), new_blocks.end());
                }
                
                break;
            }
        }
        
        // Sort blocks by address
        std::sort(blocks.begin(), blocks.end(),
            [](const MemoryBlock& a, const MemoryBlock& b) {
                return a.address < b.address;
            });
    }
    
    // Record fragmentation metrics if monitoring enabled
    if (impl_->real_time_monitoring_enabled) {
        auto metrics = analyzeCurrentFragmentation(MemoryType::HEAP);
        impl_->fragmentation_history.push_back(metrics);
    }
}

void MemoryFragmentationAnalyzer::trackDeallocation(uintptr_t address) {
    for (auto& [type, blocks] : impl_->memory_blocks) {
        for (auto& block : blocks) {
            if (block.address == address && !block.is_free) {
                block.is_free = true;
                block.owner = "system";
                
                // Coalesce adjacent free blocks
                coalesceAdjacentBlocks(blocks);
                break;
            }
        }
    }
}

void MemoryFragmentationAnalyzer::trackAllocationRequest(const AllocationRequest& request) {
    impl_->allocation_history.push_back(request);
}

FragmentationMetrics MemoryFragmentationAnalyzer::analyzeCurrentFragmentation(MemoryType type) const {
    FragmentationMetrics metrics{};
    
    auto it = impl_->memory_blocks.find(type);
    if (it == impl_->memory_blocks.end()) {
        return metrics;
    }
    
    const auto& blocks = it->second;
    
    // Calculate basic metrics
    for (const auto& block : blocks) {
        if (block.is_free) {
            metrics.total_free_memory += block.size;
            metrics.largest_free_block = std::max(metrics.largest_free_block, block.size);
            metrics.number_of_fragments++;
        } else {
            metrics.total_allocated_memory += block.size;
            
            // Calculate age
            auto age = std::chrono::steady_clock::now() - block.allocation_time;
            metrics.avg_allocation_age += std::chrono::duration_cast<std::chrono::milliseconds>(age);
        }
    }
    
    // Calculate fragmentation ratio
    if (metrics.total_free_memory > 0) {
        metrics.fragmentation_ratio = 1.0 - 
            (static_cast<double>(metrics.largest_free_block) / metrics.total_free_memory);
    }
    
    // Calculate internal fragmentation (wasted space in allocated blocks)
    metrics.wasted_memory = computeInternalFragmentation(blocks);
    
    // Calculate allocation efficiency
    size_t total_memory = impl_->memory_pool_sizes.at(type);
    if (total_memory > 0) {
        metrics.allocation_efficiency = 
            static_cast<double>(metrics.total_allocated_memory - metrics.wasted_memory) / 
            total_memory;
    }
    
    // Average allocation age
    if (metrics.total_allocated_memory > 0) {
        size_t allocated_blocks = 0;
        for (const auto& block : blocks) {
            if (!block.is_free) allocated_blocks++;
        }
        if (allocated_blocks > 0) {
            metrics.avg_allocation_age /= allocated_blocks;
        }
    }
    
    return metrics;
}

double MemoryFragmentationAnalyzer::computeFragmentationIndex() const {
    double total_fragmentation = 0.0;
    size_t num_types = 0;
    
    for (const auto& [type, _] : impl_->memory_pool_sizes) {
        auto metrics = analyzeCurrentFragmentation(type);
        total_fragmentation += metrics.fragmentation_ratio;
        num_types++;
    }
    
    return num_types > 0 ? total_fragmentation / num_types : 0.0;
}

size_t MemoryFragmentationAnalyzer::computeLargestAllocatable(MemoryType type) const {
    auto metrics = analyzeCurrentFragmentation(type);
    return metrics.largest_free_block;
}

LongDurationAnalysis MemoryFragmentationAnalyzer::analyzeLongDurationEffects() const {
    LongDurationAnalysis analysis;
    analysis.flight_duration = impl_->flight_duration;
    
    // Simulate hourly fragmentation progression
    auto hours = impl_->flight_duration.count();
    analysis.hourly_metrics.reserve(hours);
    
    // Use historical data if available, otherwise simulate
    if (impl_->fragmentation_history.size() >= hours) {
        // Use actual historical data
        for (size_t i = 0; i < hours; ++i) {
            size_t index = (impl_->fragmentation_history.size() * i) / hours;
            analysis.hourly_metrics.push_back(impl_->fragmentation_history[index]);
        }
    } else {
        // Simulate fragmentation growth
        double current_fragmentation = 0.1; // Start at 10%
        const double growth_rate = 0.05; // 5% per hour (typical for variable allocations)
        
        for (size_t hour = 0; hour < hours; ++hour) {
            FragmentationMetrics hourly;
            hourly.fragmentation_ratio = current_fragmentation;
            
            // Simulate other metrics
            size_t total_memory = impl_->memory_pool_sizes.at(MemoryType::HEAP);
            hourly.total_free_memory = total_memory * (1.0 - current_fragmentation);
            hourly.largest_free_block = hourly.total_free_memory * (1.0 - current_fragmentation);
            hourly.number_of_fragments = static_cast<size_t>(10 * std::pow(current_fragmentation, 2));
            
            analysis.hourly_metrics.push_back(hourly);
            
            // Update fragmentation with diminishing growth
            current_fragmentation += growth_rate * (1.0 - current_fragmentation);
            current_fragmentation = std::min(current_fragmentation, 0.95); // Cap at 95%
            
            // Track peak
            if (current_fragmentation > analysis.peak_fragmentation) {
                analysis.peak_fragmentation = current_fragmentation;
                analysis.time_to_peak = std::chrono::hours(hour);
            }
        }
    }
    
    // Calculate growth rate
    if (analysis.hourly_metrics.size() >= 2) {
        double start_frag = analysis.hourly_metrics.front().fragmentation_ratio;
        double end_frag = analysis.hourly_metrics.back().fragmentation_ratio;
        analysis.fragmentation_growth_rate = (end_frag - start_frag) / hours;
    }
    
    // Count failed allocations from history
    for (const auto& request : impl_->allocation_history) {
        if (!request.succeeded) {
            analysis.failed_allocations++;
        }
    }
    
    // Estimate time to failure (when fragmentation reaches critical level)
    const double critical_fragmentation = 0.9; // 90% fragmentation
    if (analysis.fragmentation_growth_rate > 0) {
        double current = analysis.hourly_metrics.back().fragmentation_ratio;
        double hours_to_critical = (critical_fragmentation - current) / analysis.fragmentation_growth_rate;
        analysis.estimated_time_to_failure = std::chrono::hours(static_cast<int>(hours_to_critical));
    }
    
    return analysis;
}

std::chrono::hours MemoryFragmentationAnalyzer::predictTimeToExhaustion() const {
    auto analysis = analyzeLongDurationEffects();
    return analysis.estimated_time_to_failure;
}

double MemoryFragmentationAnalyzer::predictFragmentationAtTime(std::chrono::hours flight_time) const {
    auto analysis = analyzeLongDurationEffects();
    
    size_t hour = flight_time.count();
    if (hour < analysis.hourly_metrics.size()) {
        return analysis.hourly_metrics[hour].fragmentation_ratio;
    }
    
    // Extrapolate if beyond simulated time
    if (!analysis.hourly_metrics.empty() && analysis.fragmentation_growth_rate > 0) {
        double last_known = analysis.hourly_metrics.back().fragmentation_ratio;
        double extrapolated = last_known + 
            analysis.fragmentation_growth_rate * (hour - analysis.hourly_metrics.size());
        return std::min(extrapolated, 1.0);
    }
    
    return 0.0;
}

std::map<size_t, uint32_t> MemoryFragmentationAnalyzer::analyzeAllocationSizeDistribution() const {
    std::map<size_t, uint32_t> distribution;
    
    for (const auto& request : impl_->allocation_history) {
        distribution[request.size]++;
    }
    
    return distribution;
}

std::vector<std::pair<size_t, double>> MemoryFragmentationAnalyzer::identifyFragmentationHotspots() const {
    std::vector<std::pair<size_t, double>> hotspots;
    
    // Analyze allocation patterns by size
    auto size_distribution = analyzeAllocationSizeDistribution();
    
    // Calculate fragmentation contribution by size
    for (const auto& [size, count] : size_distribution) {
        // Sizes that don't align well with pool boundaries cause more fragmentation
        double alignment_penalty = 0.0;
        
        switch (impl_->allocation_pattern) {
            case AllocationPattern::POWER_OF_TWO: {
                // Calculate waste for power-of-two allocator
                size_t rounded_size = 1;
                while (rounded_size < size) rounded_size <<= 1;
                alignment_penalty = static_cast<double>(rounded_size - size) / rounded_size;
                break;
            }
            case AllocationPattern::FIXED_SIZE: {
                // Fixed size blocks - waste depends on block size
                const size_t block_size = 256; // Example fixed size
                size_t blocks_needed = (size + block_size - 1) / block_size;
                alignment_penalty = static_cast<double>(blocks_needed * block_size - size) / 
                                  (blocks_needed * block_size);
                break;
            }
            default:
                alignment_penalty = 0.1; // Default penalty
        }
        
        double fragmentation_score = count * alignment_penalty;
        hotspots.push_back({size, fragmentation_score});
    }
    
    // Sort by fragmentation contribution
    std::sort(hotspots.begin(), hotspots.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    
    return hotspots;
}

std::vector<MemoryBlock> MemoryFragmentationAnalyzer::findMemoryLeaks() const {
    std::vector<MemoryBlock> potential_leaks;
    
    // Define leak threshold (allocations older than 1 hour with no access)
    auto leak_threshold = std::chrono::hours(1);
    auto now = std::chrono::steady_clock::now();
    
    for (const auto& [type, blocks] : impl_->memory_blocks) {
        for (const auto& block : blocks) {
            if (!block.is_free) {
                auto age = now - block.allocation_time;
                auto time_since_access = now - block.last_access_time;
                
                if (age > leak_threshold && time_since_access > leak_threshold) {
                    potential_leaks.push_back(block);
                }
            }
        }
    }
    
    return potential_leaks;
}

MemoryFragmentationAnalyzer::DefragmentationPlan MemoryFragmentationAnalyzer::planDefragmentation() const {
    DefragmentationPlan plan;
    
    // Only plan defragmentation for heap memory
    auto it = impl_->memory_blocks.find(MemoryType::HEAP);
    if (it == impl_->memory_blocks.end()) {
        return plan;
    }
    
    auto blocks = it->second; // Make a copy for planning
    
    // Find allocated blocks that could be relocated
    std::vector<MemoryBlock> allocated_blocks;
    for (const auto& block : blocks) {
        if (!block.is_free) {
            allocated_blocks.push_back(block);
        }
    }
    
    // Sort by address to compact towards beginning
    std::sort(allocated_blocks.begin(), allocated_blocks.end(),
              [](const auto& a, const auto& b) { return a.address < b.address; });
    
    // Plan relocations
    uintptr_t current_address = blocks.front().address;
    
    for (const auto& block : allocated_blocks) {
        if (block.address != current_address) {
            plan.relocations.push_back({block.address, current_address});
            plan.memory_recovered += (block.address - current_address);
        }
        current_address += block.size;
    }
    
    // Estimate time based on memory copy operations
    const double bytes_per_microsecond = 1000.0; // 1GB/s copy speed
    size_t total_bytes_to_move = 0;
    
    for (const auto& relocation : plan.relocations) {
        // Find block size
        auto block_it = std::find_if(allocated_blocks.begin(), allocated_blocks.end(),
            [&relocation](const auto& b) { return b.address == relocation.first; });
        
        if (block_it != allocated_blocks.end()) {
            total_bytes_to_move += block_it->size;
        }
    }
    
    plan.estimated_duration = std::chrono::microseconds(
        static_cast<int64_t>(total_bytes_to_move / bytes_per_microsecond)
    );
    
    // Calculate fragmentation improvement
    auto current_metrics = analyzeCurrentFragmentation(MemoryType::HEAP);
    plan.fragmentation_improvement = current_metrics.fragmentation_ratio * 0.8; // 80% improvement
    
    // Determine safety
    plan.is_safe_during_flight = plan.estimated_duration < std::chrono::milliseconds(10) &&
                                plan.relocations.size() < 50;
    
    return plan;
}

bool MemoryFragmentationAnalyzer::canSafelyDefragment() const {
    auto plan = planDefragmentation();
    return plan.is_safe_during_flight;
}

std::chrono::microseconds MemoryFragmentationAnalyzer::estimateDefragmentationTime() const {
    auto plan = planDefragmentation();
    return plan.estimated_duration;
}

MemoryFragmentationAnalyzer::AllocationStrategy 
MemoryFragmentationAnalyzer::recommendOptimalStrategy() const {
    AllocationStrategy strategy;
    
    // Analyze allocation patterns
    auto size_distribution = analyzeAllocationSizeDistribution();
    
    // Calculate statistics
    std::vector<size_t> sizes;
    for (const auto& [size, count] : size_distribution) {
        for (uint32_t i = 0; i < count; ++i) {
            sizes.push_back(size);
        }
    }
    
    if (sizes.empty()) {
        strategy.pattern = AllocationPattern::FIXED_SIZE;
        return strategy;
    }
    
    // Calculate variance
    double mean = std::accumulate(sizes.begin(), sizes.end(), 0.0) / sizes.size();
    double variance = 0.0;
    for (size_t size : sizes) {
        variance += std::pow(size - mean, 2);
    }
    variance /= sizes.size();
    
    // Recommend strategy based on variance
    if (variance < mean * 0.1) {
        // Low variance - fixed size is efficient
        strategy.pattern = AllocationPattern::FIXED_SIZE;
        strategy.parameters["block_size"] = mean;
    } else if (size_distribution.size() < 10) {
        // Few distinct sizes - pool based
        strategy.pattern = AllocationPattern::POOL_BASED;
        int pool_index = 0;
        for (const auto& [size, count] : size_distribution) {
            strategy.parameters["pool_" + std::to_string(pool_index)] = size;
            pool_index++;
        }
    } else {
        // High variance - buddy system or power of two
        strategy.pattern = AllocationPattern::BUDDY_SYSTEM;
        strategy.parameters["min_block_size"] = *std::min_element(sizes.begin(), sizes.end());
        strategy.parameters["max_block_size"] = *std::max_element(sizes.begin(), sizes.end());
    }
    
    // Predict fragmentation with this strategy
    strategy.predicted_fragmentation = evaluateStrategyEffectiveness(strategy);
    
    return strategy;
}

double MemoryFragmentationAnalyzer::evaluateStrategyEffectiveness(
    const AllocationStrategy& strategy) const {
    
    // Simulate allocations with given strategy
    double total_waste = 0.0;
    auto size_distribution = analyzeAllocationSizeDistribution();
    
    for (const auto& [size, count] : size_distribution) {
        double waste = 0.0;
        
        switch (strategy.pattern) {
            case AllocationPattern::FIXED_SIZE: {
                double block_size = strategy.parameters.at("block_size");
                size_t blocks_needed = (size + block_size - 1) / block_size;
                waste = (blocks_needed * block_size - size) / (blocks_needed * block_size);
                break;
            }
            case AllocationPattern::POWER_OF_TWO: {
                size_t rounded_size = 1;
                while (rounded_size < size) rounded_size <<= 1;
                waste = static_cast<double>(rounded_size - size) / rounded_size;
                break;
            }
            case AllocationPattern::BUDDY_SYSTEM: {
                // Similar to power of two but with better splitting
                size_t buddy_size = 1;
                while (buddy_size < size) buddy_size <<= 1;
                waste = static_cast<double>(buddy_size - size) / buddy_size * 0.7; // 30% better
                break;
            }
            case AllocationPattern::POOL_BASED: {
                // Find best fitting pool
                size_t best_pool_size = SIZE_MAX;
                for (const auto& [key, value] : strategy.parameters) {
                    if (key.substr(0, 5) == "pool_") {
                        size_t pool_size = static_cast<size_t>(value);
                        if (pool_size >= size && pool_size < best_pool_size) {
                            best_pool_size = pool_size;
                        }
                    }
                }
                if (best_pool_size != SIZE_MAX) {
                    waste = static_cast<double>(best_pool_size - size) / best_pool_size;
                }
                break;
            }
            default:
                waste = 0.2; // Default 20% waste
        }
        
        total_waste += waste * count;
    }
    
    return total_waste / size_distribution.size();
}

MemoryFragmentationAnalyzer::CertificationReport 
MemoryFragmentationAnalyzer::generateCertificationReport() const {
    CertificationReport report;
    
    // Get worst-case metrics
    report.worst_case_metrics = analyzeCurrentFragmentation(MemoryType::HEAP);
    
    // Long duration analysis
    report.long_duration_analysis = analyzeLongDurationEffects();
    
    // Check for violations
    if (report.worst_case_metrics.fragmentation_ratio > 0.7) {
        report.violations.push_back("Fragmentation ratio exceeds 70% threshold");
    }
    
    if (report.long_duration_analysis.failed_allocations > 0) {
        report.violations.push_back("Memory allocation failures detected");
    }
    
    if (report.long_duration_analysis.estimated_time_to_failure < std::chrono::hours(24)) {
        report.violations.push_back("Estimated time to memory exhaustion less than 24 hours");
    }
    
    // Calculate safety margins
    report.safety_margins["fragmentation_margin"] = 
        1.0 - report.worst_case_metrics.fragmentation_ratio;
    report.safety_margins["allocation_efficiency"] = 
        report.worst_case_metrics.allocation_efficiency;
    
    // Determine certification status
    report.meets_do178c_memory_requirements = report.violations.empty();
    
    // Certified flight duration (with 50% safety margin)
    if (report.long_duration_analysis.estimated_time_to_failure > std::chrono::hours(0)) {
        report.certified_flight_duration = 
            report.long_duration_analysis.estimated_time_to_failure / 2;
    } else {
        report.certified_flight_duration = impl_->flight_duration;
    }
    
    return report;
}

bool MemoryFragmentationAnalyzer::validateMemoryRequirements() const {
    auto report = generateCertificationReport();
    return report.meets_do178c_memory_requirements;
}

MemoryFragmentationAnalyzer::HeapWalkResult 
MemoryFragmentationAnalyzer::walkHeap(MemoryType type) const {
    HeapWalkResult result;
    
    auto it = impl_->memory_blocks.find(type);
    if (it == impl_->memory_blocks.end()) {
        return result;
    }
    
    result.blocks = it->second;
    result.total_blocks = result.blocks.size();
    
    // Analyze blocks
    double size_sum = 0.0;
    for (const auto& block : result.blocks) {
        if (block.is_free) {
            result.free_blocks++;
            result.free_block_sizes[block.size]++;
        } else {
            result.allocated_blocks++;
        }
        size_sum += block.size;
    }
    
    // Calculate statistics
    if (result.total_blocks > 0) {
        result.average_block_size = size_sum / result.total_blocks;
        
        // Variance
        double variance = 0.0;
        for (const auto& block : result.blocks) {
            variance += std::pow(block.size - result.average_block_size, 2);
        }
        result.block_size_variance = variance / result.total_blocks;
    }
    
    return result;
}

std::vector<MemoryBlock> MemoryFragmentationAnalyzer::findAdjacentFreeBlocks() const {
    std::vector<MemoryBlock> adjacent_free;
    
    for (const auto& [type, blocks] : impl_->memory_blocks) {
        for (size_t i = 0; i < blocks.size() - 1; ++i) {
            if (blocks[i].is_free && blocks[i+1].is_free) {
                adjacent_free.push_back(blocks[i]);
                adjacent_free.push_back(blocks[i+1]);
            }
        }
    }
    
    return adjacent_free;
}

void MemoryFragmentationAnalyzer::simulateMemoryPressure(double utilization_target) {
    // Simulate allocations to reach target utilization
    auto metrics = analyzeCurrentFragmentation(MemoryType::HEAP);
    size_t total_memory = impl_->memory_pool_sizes[MemoryType::HEAP];
    size_t target_allocated = static_cast<size_t>(total_memory * utilization_target);
    
    std::uniform_int_distribution<size_t> size_dist(64, 4096);
    
    while (metrics.total_allocated_memory < target_allocated) {
        size_t alloc_size = size_dist(impl_->rng);
        
        // Find free block
        auto& blocks = impl_->memory_blocks[MemoryType::HEAP];
        for (auto& block : blocks) {
            if (block.is_free && block.size >= alloc_size) {
                // Allocate
                MemoryBlock new_block;
                new_block.address = block.address;
                new_block.size = alloc_size;
                new_block.is_free = false;
                new_block.allocation_time = std::chrono::steady_clock::now();
                new_block.owner = "simulation";
                new_block.allocation_id = impl_->allocation_history.size();
                
                trackAllocation(new_block);
                break;
            }
        }
        
        metrics = analyzeCurrentFragmentation(MemoryType::HEAP);
    }
}

void MemoryFragmentationAnalyzer::simulateAllocationPattern(
    const std::vector<size_t>& sizes, std::chrono::milliseconds interval) {
    
    auto start_time = std::chrono::steady_clock::now();
    
    for (size_t size : sizes) {
        // Simulate allocation
        AllocationRequest request;
        request.size = size;
        request.timestamp = std::chrono::steady_clock::now();
        
        // Try to allocate
        auto& blocks = impl_->memory_blocks[MemoryType::HEAP];
        bool allocated = false;
        
        for (auto& block : blocks) {
            if (block.is_free && block.size >= size) {
                MemoryBlock new_block;
                new_block.address = block.address;
                new_block.size = size;
                new_block.is_free = false;
                new_block.allocation_time = request.timestamp;
                new_block.owner = "pattern_simulation";
                
                trackAllocation(new_block);
                
                request.succeeded = true;
                request.allocated_address = new_block.address;
                allocated = true;
                break;
            }
        }
        
        if (!allocated) {
            request.succeeded = false;
        }
        
        trackAllocationRequest(request);
        
        // Wait for interval
        std::this_thread::sleep_for(interval);
    }
}

void MemoryFragmentationAnalyzer::enableRealTimeMonitoring(bool enable) {
    impl_->real_time_monitoring_enabled = enable;
}

std::vector<std::string> MemoryFragmentationAnalyzer::detectFragmentationAnomalies() const {
    std::vector<std::string> anomalies;
    
    // Check current fragmentation against threshold
    auto current_frag = computeFragmentationIndex();
    if (current_frag > impl_->fragmentation_threshold) {
        std::stringstream ss;
        ss << "Fragmentation index " << current_frag << " exceeds threshold " 
           << impl_->fragmentation_threshold;
        anomalies.push_back(ss.str());
    }
    
    // Check for rapid fragmentation growth
    if (impl_->fragmentation_history.size() >= 10) {
        double recent_growth = 0.0;
        for (size_t i = impl_->fragmentation_history.size() - 10; 
             i < impl_->fragmentation_history.size() - 1; ++i) {
            recent_growth += impl_->fragmentation_history[i+1].fragmentation_ratio - 
                           impl_->fragmentation_history[i].fragmentation_ratio;
        }
        
        if (recent_growth > 0.1) { // 10% growth in 10 samples
            anomalies.push_back("Rapid fragmentation growth detected");
        }
    }
    
    // Check for memory leaks
    auto leaks = findMemoryLeaks();
    if (!leaks.empty()) {
        std::stringstream ss;
        ss << "Potential memory leaks detected: " << leaks.size() << " blocks";
        anomalies.push_back(ss.str());
    }
    
    // Check for excessive free blocks
    auto heap_walk = walkHeap(MemoryType::HEAP);
    if (heap_walk.free_blocks > heap_walk.allocated_blocks * 2) {
        anomalies.push_back("Excessive number of free blocks indicates severe fragmentation");
    }
    
    return anomalies;
}

void MemoryFragmentationAnalyzer::setFragmentationThreshold(double threshold) {
    impl_->fragmentation_threshold = threshold;
}

double MemoryFragmentationAnalyzer::computeFragmentationRatio(
    const std::vector<MemoryBlock>& blocks) const {
    
    size_t total_free = 0;
    size_t largest_free = 0;
    
    for (const auto& block : blocks) {
        if (block.is_free) {
            total_free += block.size;
            largest_free = std::max(largest_free, block.size);
        }
    }
    
    if (total_free == 0) return 0.0;
    
    return 1.0 - (static_cast<double>(largest_free) / total_free);
}

size_t MemoryFragmentationAnalyzer::computeInternalFragmentation(
    const std::vector<MemoryBlock>& blocks) const {
    
    size_t total_waste = 0;
    
    // Calculate waste based on allocation pattern
    switch (impl_->allocation_pattern) {
        case AllocationPattern::POWER_OF_TWO: {
            for (const auto& block : blocks) {
                if (!block.is_free) {
                    size_t rounded_size = 1;
                    while (rounded_size < block.size) rounded_size <<= 1;
                    total_waste += (rounded_size - block.size);
                }
            }
            break;
        }
        case AllocationPattern::FIXED_SIZE: {
            const size_t block_size = 256; // Example
            for (const auto& block : blocks) {
                if (!block.is_free) {
                    size_t remainder = block.size % block_size;
                    if (remainder > 0) {
                        total_waste += (block_size - remainder);
                    }
                }
            }
            break;
        }
        default:
            // Assume 10% average internal fragmentation
            for (const auto& block : blocks) {
                if (!block.is_free) {
                    total_waste += static_cast<size_t>(block.size * 0.1);
                }
            }
    }
    
    return total_waste;
}

size_t MemoryFragmentationAnalyzer::computeExternalFragmentation(
    const std::vector<MemoryBlock>& blocks) const {
    
    // External fragmentation is free space that can't be used due to size
    size_t unusable_free_space = 0;
    const size_t min_useful_size = 64; // Minimum allocation size
    
    for (const auto& block : blocks) {
        if (block.is_free && block.size < min_useful_size) {
            unusable_free_space += block.size;
        }
    }
    
    return unusable_free_space;
}

double MemoryFragmentationAnalyzer::fitFragmentationGrowthModel(
    const std::vector<FragmentationMetrics>& history) const {
    
    if (history.size() < 2) return 0.0;
    
    // Simple linear regression
    double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_x2 = 0.0;
    
    for (size_t i = 0; i < history.size(); ++i) {
        double x = static_cast<double>(i);
        double y = history[i].fragmentation_ratio;
        
        sum_x += x;
        sum_y += y;
        sum_xy += x * y;
        sum_x2 += x * x;
    }
    
    double n = static_cast<double>(history.size());
    double slope = (n * sum_xy - sum_x * sum_y) / (n * sum_x2 - sum_x * sum_x);
    
    return slope; // Growth rate per sample
}

std::vector<double> MemoryFragmentationAnalyzer::computeFragmentationTrend() const {
    std::vector<double> trend;
    
    for (const auto& metrics : impl_->fragmentation_history) {
        trend.push_back(metrics.fragmentation_ratio);
    }
    
    return trend;
}

std::vector<MemoryBlock> MemoryFragmentationAnalyzer::coalesceAdjacentBlocks(
    const std::vector<MemoryBlock>& blocks) const {
    
    std::vector<MemoryBlock> coalesced;
    
    if (blocks.empty()) return coalesced;
    
    MemoryBlock current = blocks[0];
    
    for (size_t i = 1; i < blocks.size(); ++i) {
        if (current.is_free && blocks[i].is_free &&
            (current.address + current.size) == blocks[i].address) {
            // Merge blocks
            current.size += blocks[i].size;
        } else {
            // Can't merge, save current and start new
            coalesced.push_back(current);
            current = blocks[i];
        }
    }
    
    coalesced.push_back(current);
    
    return coalesced;
}

size_t MemoryFragmentationAnalyzer::estimateCoalescingBenefit() const {
    size_t total_benefit = 0;
    
    for (const auto& [type, blocks] : impl_->memory_blocks) {
        auto coalesced = coalesceAdjacentBlocks(blocks);
        
        // Benefit is reduction in number of blocks
        size_t block_reduction = blocks.size() - coalesced.size();
        
        // Each block has overhead (headers, etc.)
        const size_t block_overhead = 16; // bytes
        total_benefit += block_reduction * block_overhead;
    }
    
    return total_benefit;
}

// MemoryPoolAnalyzer implementation
struct MemoryPoolAnalyzer::Impl {
    std::map<size_t, std::vector<bool>> pool_occupancy; // size -> occupancy bitmap
};

MemoryPoolAnalyzer::MemoryPoolAnalyzer() : impl_(std::make_unique<Impl>()) {}
MemoryPoolAnalyzer::~MemoryPoolAnalyzer() = default;

MemoryPoolAnalyzer::PoolConfiguration MemoryPoolAnalyzer::optimizePoolConfiguration(
    const std::map<size_t, uint32_t>& allocation_histogram,
    size_t available_memory) const {
    
    PoolConfiguration config;
    config.total_memory = available_memory;
    config.pattern = AllocationPattern::POOL_BASED;
    
    // Group similar sizes to reduce pool count
    std::map<size_t, uint32_t> grouped_sizes;
    
    for (const auto& [size, count] : allocation_histogram) {
        // Round up to next power of 2 or common size
        size_t pool_size = size;
        if (size <= 64) pool_size = 64;
        else if (size <= 128) pool_size = 128;
        else if (size <= 256) pool_size = 256;
        else if (size <= 512) pool_size = 512;
        else if (size <= 1024) pool_size = 1024;
        else if (size <= 4096) pool_size = 4096;
        else pool_size = ((size + 4095) / 4096) * 4096; // Round to 4K
        
        grouped_sizes[pool_size] += count;
    }
    
    // Allocate memory proportionally with some headroom
    size_t total_requests = 0;
    for (const auto& [size, count] : grouped_sizes) {
        total_requests += count;
    }
    
    for (const auto& [size, count] : grouped_sizes) {
        double proportion = static_cast<double>(count) / total_requests;
        size_t pool_memory = static_cast<size_t>(available_memory * proportion * 1.2); // 20% headroom
        uint32_t block_count = pool_memory / size;
        
        if (block_count > 0) {
            config.block_sizes_and_counts[size] = block_count;
        }
    }
    
    return config;
}

MemoryPoolAnalyzer::PoolMetrics MemoryPoolAnalyzer::analyzePoolEfficiency(
    const PoolConfiguration& config) const {
    
    PoolMetrics metrics;
    
    size_t total_pool_memory = 0;
    size_t total_usable_memory = 0;
    
    for (const auto& [size, count] : config.block_sizes_and_counts) {
        size_t pool_memory = size * count;
        total_pool_memory += pool_memory;
        
        // Simulate utilization
        auto it = impl_->pool_occupancy.find(size);
        if (it != impl_->pool_occupancy.end()) {
            size_t used_blocks = 0;
            for (bool occupied : it->second) {
                if (occupied) used_blocks++;
            }
            
            double utilization = static_cast<double>(used_blocks) / count;
            metrics.utilization_by_size[size] = utilization;
            total_usable_memory += used_blocks * size;
        } else {
            // Assume 75% utilization if no data
            metrics.utilization_by_size[size] = 0.75;
            total_usable_memory += static_cast<size_t>(count * size * 0.75);
        }
    }
    
    metrics.overall_utilization = total_pool_memory > 0 ? 
        static_cast<double>(total_usable_memory) / total_pool_memory : 0.0;
    
    metrics.wasted_memory = config.total_memory - total_pool_memory;
    
    // Calculate fragmentation index (unused blocks in pools)
    double total_fragmentation = 0.0;
    for (const auto& [size, utilization] : metrics.utilization_by_size) {
        total_fragmentation += (1.0 - utilization);
    }
    metrics.fragmentation_index = total_fragmentation / metrics.utilization_by_size.size();
    
    return metrics;
}

std::vector<size_t> MemoryPoolAnalyzer::recommendBlockSizes(
    const std::vector<size_t>& requested_sizes) const {
    
    // Analyze size distribution
    std::map<size_t, uint32_t> size_counts;
    for (size_t size : requested_sizes) {
        size_counts[size]++;
    }
    
    // Find natural clusters using simple algorithm
    std::vector<size_t> recommended;
    
    // Standard sizes that work well in practice
    const std::vector<size_t> standard_sizes = {
        64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384
    };
    
    // For each standard size, check if there's demand
    for (size_t std_size : standard_sizes) {
        uint32_t demand = 0;
        
        // Count requests that would fit in this size
        for (const auto& [req_size, count] : size_counts) {
            if (req_size <= std_size && 
                (recommended.empty() || req_size > recommended.back())) {
                demand += count;
            }
        }
        
        // Include this size if there's significant demand
        if (demand > requested_sizes.size() / 20) { // 5% threshold
            recommended.push_back(std_size);
        }
    }
    
    return recommended;
}

bool MemoryPoolAnalyzer::isPoolStableForDuration(
    const PoolConfiguration& config, std::chrono::hours duration) const {
    
    // Simulate allocation/deallocation patterns over time
    const size_t iterations = duration.count() * 60; // Per minute simulation
    
    // Initialize pool occupancy
    std::map<size_t, std::vector<bool>> occupancy;
    for (const auto& [size, count] : config.block_sizes_and_counts) {
        occupancy[size] = std::vector<bool>(count, false);
    }
    
    // Random allocation pattern
    std::mt19937 rng(42); // Deterministic for analysis
    std::uniform_real_distribution<> alloc_prob(0.0, 1.0);
    
    size_t total_failures = 0;
    
    for (size_t i = 0; i < iterations; ++i) {
        // Try random allocations
        for (const auto& [size, count] : config.block_sizes_and_counts) {
            if (alloc_prob(rng) < 0.1) { // 10% chance per iteration
                // Try to allocate
                bool allocated = false;
                for (size_t j = 0; j < occupancy[size].size(); ++j) {
                    if (!occupancy[size][j]) {
                        occupancy[size][j] = true;
                        allocated = true;
                        break;
                    }
                }
                
                if (!allocated) {
                    total_failures++;
                }
            }
            
            // Random deallocations
            if (alloc_prob(rng) < 0.1) { // 10% chance
                for (size_t j = 0; j < occupancy[size].size(); ++j) {
                    if (occupancy[size][j] && alloc_prob(rng) < 0.5) {
                        occupancy[size][j] = false;
                        break;
                    }
                }
            }
        }
    }
    
    // Pool is stable if failure rate is low
    double failure_rate = static_cast<double>(total_failures) / iterations;
    return failure_rate < 0.01; // Less than 1% failure rate
}

// StackFragmentationAnalyzer implementation
struct StackFragmentationAnalyzer::Impl {
    std::vector<StackFrame> stack_frames;
    size_t peak_usage = 0;
    size_t stack_base = 0x7FFFFFFF; // Example stack base address
    size_t stack_size = 1024 * 1024; // 1MB stack
};

StackFragmentationAnalyzer::StackFragmentationAnalyzer() : impl_(std::make_unique<Impl>()) {}
StackFragmentationAnalyzer::~StackFragmentationAnalyzer() = default;

void StackFragmentationAnalyzer::pushFrame(const StackFrame& frame) {
    impl_->stack_frames.push_back(frame);
    
    // Update peak usage
    size_t current_usage = 0;
    for (const auto& f : impl_->stack_frames) {
        current_usage += f.size;
    }
    impl_->peak_usage = std::max(impl_->peak_usage, current_usage);
}

void StackFragmentationAnalyzer::popFrame() {
    if (!impl_->stack_frames.empty()) {
        impl_->stack_frames.pop_back();
    }
}

StackFragmentationAnalyzer::StackMetrics StackFragmentationAnalyzer::analyzeStackUsage() const {
    StackMetrics metrics;
    
    metrics.peak_usage = impl_->peak_usage;
    
    // Calculate current usage
    metrics.current_usage = 0;
    for (const auto& frame : impl_->stack_frames) {
        metrics.current_usage += frame.size;
        metrics.usage_by_function[frame.function_name] += frame.size;
        metrics.max_call_depth = std::max(metrics.max_call_depth, frame.call_depth);
        metrics.largest_frame = std::max(metrics.largest_frame, frame.size);
    }
    
    // Calculate fragmentation (unused space between frames)
    if (!impl_->stack_frames.empty()) {
        size_t expected_contiguous_size = metrics.current_usage;
        size_t actual_span = impl_->stack_base - 
            (impl_->stack_frames.back().base_address - impl_->stack_frames.back().size);
        
        if (actual_span > expected_contiguous_size) {
            metrics.fragmentation_ratio = 
                static_cast<double>(actual_span - expected_contiguous_size) / actual_span;
        }
    }
    
    return metrics;
}

size_t StackFragmentationAnalyzer::predictWorstCaseStackUsage() const {
    // Analyze call patterns to predict worst case
    std::map<std::string, size_t> max_frame_sizes;
    std::map<std::string, uint32_t> max_recursion_depth;
    
    for (const auto& frame : impl_->stack_frames) {
        max_frame_sizes[frame.function_name] = 
            std::max(max_frame_sizes[frame.function_name], frame.size);
        max_recursion_depth[frame.function_name] = 
            std::max(max_recursion_depth[frame.function_name], frame.call_depth);
    }
    
    // Estimate worst case as sum of all maximum frame sizes with recursion
    size_t worst_case = 0;
    for (const auto& [func, size] : max_frame_sizes) {
        uint32_t depth = max_recursion_depth[func];
        worst_case += size * (depth + 1); // Account for potential recursion
    }
    
    // Add safety factor
    return static_cast<size_t>(worst_case * 1.2); // 20% safety margin
}

std::vector<std::string> StackFragmentationAnalyzer::identifyStackHogs() const {
    std::vector<std::pair<std::string, size_t>> function_usage;
    
    auto metrics = analyzeStackUsage();
    for (const auto& [func, usage] : metrics.usage_by_function) {
        function_usage.push_back({func, usage});
    }
    
    // Sort by usage
    std::sort(function_usage.begin(), function_usage.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    
    // Return top 10 stack hogs
    std::vector<std::string> hogs;
    for (size_t i = 0; i < std::min(size_t(10), function_usage.size()); ++i) {
        hogs.push_back(function_usage[i].first);
    }
    
    return hogs;
}

bool StackFragmentationAnalyzer::hasStackOverflowRisk(size_t safety_margin) const {
    size_t worst_case = predictWorstCaseStackUsage();
    return (worst_case + safety_margin) > impl_->stack_size;
}

size_t StackFragmentationAnalyzer::computeStackSafetyMargin() const {
    size_t worst_case = predictWorstCaseStackUsage();
    return worst_case < impl_->stack_size ? impl_->stack_size - worst_case : 0;
}

} // namespace performance
} // namespace autopilot