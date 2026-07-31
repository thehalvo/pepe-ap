#include "cache_wcet_analysis.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <sstream>
#include <queue>
#include <bitset>

namespace autopilot {
namespace performance {

// CacheWCETAnalyzer implementation
struct CacheWCETAnalyzer::Impl {
    std::vector<CacheConfiguration> cache_hierarchy;
    std::vector<MemoryAccessPattern> memory_trace;
    std::map<CacheType, CacheState> cache_states;
    
    // Abstract interpretation state
    std::map<CacheType, AbstractCacheState> abstract_states;
    
    // Statistics
    std::map<CacheType, std::map<uintptr_t, uint64_t>> access_counts;
    std::map<CacheType, std::map<CacheMissType, uint64_t>> miss_statistics;
    
    // Configuration parameters
    const size_t ADDRESS_BITS = 32;
    const size_t PAGE_SIZE = 4096;
};

CacheWCETAnalyzer::CacheWCETAnalyzer() : impl_(std::make_unique<Impl>()) {}
CacheWCETAnalyzer::~CacheWCETAnalyzer() = default;

void CacheWCETAnalyzer::configureCacheHierarchy(const std::vector<CacheConfiguration>& configs) {
    impl_->cache_hierarchy = configs;
    
    // Initialize cache states
    for (const auto& config : configs) {
        CacheState state;
        size_t num_sets = config.size_bytes / (config.line_size_bytes * config.associativity);
        state.sets.resize(num_sets);
        state.access_counter = 0;
        impl_->cache_states[config.type] = state;
        
        // Initialize abstract state
        impl_->abstract_states[config.type] = AbstractCacheState();
    }
}

void CacheWCETAnalyzer::setMemoryAccessTrace(const std::vector<MemoryAccessPattern>& trace) {
    impl_->memory_trace = trace;
}

CacheWCETAnalyzer::AbstractCacheState CacheWCETAnalyzer::performAbstractInterpretation(
    const std::vector<MemoryAccessPattern>& access_sequence) const {
    
    AbstractCacheState state;
    
    // Track access patterns for each address
    std::map<uintptr_t, std::vector<size_t>> access_positions;
    
    for (size_t i = 0; i < access_sequence.size(); ++i) {
        const auto& access = access_sequence[i];
        access_positions[access.address].push_back(i);
    }
    
    // Classify each address based on access pattern
    for (const auto& [addr, positions] : access_positions) {
        if (positions.size() == 1) {
            // Single access - first miss
            state.address_classification[addr] = AbstractCacheState::FIRST_MISS;
        } else {
            // Multiple accesses - need to analyze conflicts
            bool always_hit = true;
            bool always_miss = true;
            
            // Check for conflicts with other addresses
            for (const auto& config : impl_->cache_hierarchy) {
                if (config.type == CacheType::L1_DATA || config.type == CacheType::L1_INSTRUCTION) {
                    size_t set_index = calculateSetIndex(addr, config);
                    
                    // Count conflicting addresses in same set
                    size_t conflicts = 0;
                    for (const auto& [other_addr, _] : access_positions) {
                        if (other_addr != addr && 
                            calculateSetIndex(other_addr, config) == set_index) {
                            conflicts++;
                        }
                    }
                    
                    if (conflicts >= config.associativity) {
                        always_hit = false; // May be evicted
                    }
                    if (conflicts == 0) {
                        always_miss = false; // No conflicts, likely hit
                    }
                }
            }
            
            if (always_hit) {
                state.address_classification[addr] = AbstractCacheState::ALWAYS_HIT;
            } else if (always_miss) {
                state.address_classification[addr] = AbstractCacheState::ALWAYS_MISS;
            } else {
                state.address_classification[addr] = AbstractCacheState::NOT_CLASSIFIED;
            }
        }
    }
    
    // Analyze loop-carried dependencies
    std::map<std::string, std::set<uintptr_t>> loop_working_sets;
    for (const auto& access : access_sequence) {
        if (access.loop_iteration > 0) {
            loop_working_sets[access.instruction_id].insert(access.address);
        }
    }
    
    state.loop_carried_state = loop_working_sets;
    
    return state;
}

CacheWCETAnalyzer::MustMayAnalysis CacheWCETAnalyzer::analyzeCachePersistence(
    const std::vector<MemoryAccessPattern>& critical_path) const {
    
    MustMayAnalysis analysis;
    
    // Initialize with first cache configuration (typically L1)
    if (impl_->cache_hierarchy.empty()) return analysis;
    
    const auto& cache_config = impl_->cache_hierarchy[0];
    size_t num_sets = cache_config.size_bytes / 
                     (cache_config.line_size_bytes * cache_config.associativity);
    
    // Track cache contents through execution
    std::vector<std::set<uintptr_t>> must_sets(num_sets);
    std::vector<std::set<uintptr_t>> may_sets(num_sets);
    
    // Process each access
    for (const auto& access : critical_path) {
        size_t set_index = calculateSetIndex(access.address, cache_config);
        uintptr_t tag = calculateTag(access.address, cache_config);
        
        // Update must analysis (under-approximation)
        if (must_sets[set_index].size() < cache_config.associativity) {
            must_sets[set_index].insert(tag);
            analysis.must_cache.insert(access.address);
        } else {
            // Check if already in must set
            if (must_sets[set_index].find(tag) == must_sets[set_index].end()) {
                // Eviction needed - remove oldest (simplified)
                if (!must_sets[set_index].empty()) {
                    must_sets[set_index].erase(must_sets[set_index].begin());
                }
            }
        }
        
        // Update may analysis (over-approximation)
        may_sets[set_index].insert(tag);
        analysis.may_cache.insert(access.address);
        
        // Calculate persistence probability
        size_t total_accesses_to_set = may_sets[set_index].size();
        double persistence_prob = 1.0;
        
        if (total_accesses_to_set > cache_config.associativity) {
            // Probability of not being evicted
            persistence_prob = static_cast<double>(cache_config.associativity) / 
                             total_accesses_to_set;
        }
        
        analysis.persistence_probability[access.address] = persistence_prob;
    }
    
    return analysis;
}

CacheAnalysisResult CacheWCETAnalyzer::analyzeWCET() const {
    CacheAnalysisResult result;
    
    // Perform abstract interpretation
    auto abstract_state = performAbstractInterpretation(impl_->memory_trace);
    
    // Calculate WCET with and without cache
    std::chrono::microseconds wcet_with_cache{0};
    std::chrono::microseconds wcet_without_cache{0};
    
    // Process each memory access
    for (const auto& access : impl_->memory_trace) {
        // Find relevant cache configuration
        CacheType cache_type = access.is_read ? CacheType::L1_DATA : CacheType::L1_DATA;
        
        auto config_it = std::find_if(impl_->cache_hierarchy.begin(), 
                                      impl_->cache_hierarchy.end(),
                                      [cache_type](const auto& cfg) {
                                          return cfg.type == cache_type;
                                      });
        
        if (config_it != impl_->cache_hierarchy.end()) {
            const auto& config = *config_it;
            
            // Check abstract state
            auto class_it = abstract_state.address_classification.find(access.address);
            if (class_it != abstract_state.address_classification.end()) {
                switch (class_it->second) {
                    case AbstractCacheState::ALWAYS_HIT:
                        wcet_with_cache += config.hit_latency;
                        result.total_hits[cache_type]++;
                        break;
                        
                    case AbstractCacheState::ALWAYS_MISS:
                    case AbstractCacheState::FIRST_MISS:
                        wcet_with_cache += config.miss_latency;
                        result.total_misses[cache_type]++;
                        result.miss_breakdown[cache_type][CacheMissType::COMPULSORY]++;
                        break;
                        
                    case AbstractCacheState::NOT_CLASSIFIED:
                        // Pessimistic: assume miss
                        wcet_with_cache += config.miss_latency;
                        result.total_misses[cache_type]++;
                        result.miss_breakdown[cache_type][CacheMissType::CONFLICT]++;
                        break;
                }
            } else {
                // Unknown - assume miss
                wcet_with_cache += config.miss_latency;
                result.total_misses[cache_type]++;
            }
            
            // Without cache is always miss penalty
            wcet_without_cache += config.miss_latency;
        }
    }
    
    result.wcet_with_cache = wcet_with_cache;
    result.wcet_without_cache = wcet_without_cache;
    
    // Calculate improvement ratio
    if (wcet_without_cache.count() > 0) {
        result.wcet_improvement_ratio = 
            static_cast<double>(wcet_without_cache.count() - wcet_with_cache.count()) /
            wcet_without_cache.count();
    }
    
    // Calculate hit rates
    for (const auto& [cache_type, hits] : result.total_hits) {
        uint64_t total = hits + result.total_misses[cache_type];
        if (total > 0) {
            result.hit_rates[cache_type] = static_cast<double>(hits) / total;
        }
    }
    
    // Detect anomalies
    auto anomalies = detectTimingAnomalies();
    for (const auto& anomaly : anomalies) {
        result.cache_anomalies.push_back(anomaly.description);
    }
    
    return result;
}

std::chrono::microseconds CacheWCETAnalyzer::computeCacheAwareWCET(
    const std::vector<MemoryAccessPattern>& execution_path) const {
    
    // Temporary analysis with given path
    auto saved_trace = impl_->memory_trace;
    impl_->memory_trace = execution_path;
    
    auto result = analyzeWCET();
    
    impl_->memory_trace = saved_trace;
    
    return result.wcet_with_cache;
}

CacheWCETAnalyzer::LoopCacheAnalysis CacheWCETAnalyzer::analyzeLoopCacheBehavior(
    const std::string& loop_id,
    const std::vector<MemoryAccessPattern>& loop_accesses) const {
    
    LoopCacheAnalysis analysis;
    analysis.loop_id = loop_id;
    
    // Extract unique addresses accessed in loop
    std::set<uintptr_t> unique_addresses;
    std::map<uint32_t, std::set<uintptr_t>> iteration_addresses;
    
    for (const auto& access : loop_accesses) {
        unique_addresses.insert(access.address);
        iteration_addresses[access.loop_iteration].insert(access.address);
    }
    
    // Calculate working set size
    analysis.working_set_size = unique_addresses.size() * 
                               impl_->cache_hierarchy[0].line_size_bytes;
    
    // Check if fits in cache
    analysis.fits_in_cache = analysis.working_set_size <= impl_->cache_hierarchy[0].size_bytes;
    
    // Calculate reuse between iterations
    if (iteration_addresses.size() >= 2) {
        auto it = iteration_addresses.begin();
        auto prev_addresses = it->second;
        ++it;
        
        size_t total_reuse = 0;
        size_t total_accesses = 0;
        
        for (; it != iteration_addresses.end(); ++it) {
            const auto& curr_addresses = it->second;
            
            // Count addresses reused from previous iteration
            for (const auto& addr : curr_addresses) {
                if (prev_addresses.find(addr) != prev_addresses.end()) {
                    total_reuse++;
                }
                total_accesses++;
            }
            
            prev_addresses = curr_addresses;
        }
        
        analysis.cache_reuse_ratio = total_accesses > 0 ? 
            static_cast<double>(total_reuse) / total_accesses : 0.0;
    }
    
    // Analyze timing for first vs steady-state iterations
    if (!loop_accesses.empty()) {
        // First iteration - mostly cold misses
        size_t first_iter_accesses = 0;
        std::chrono::microseconds first_iter_time{0};
        
        for (const auto& access : loop_accesses) {
            if (access.loop_iteration == 0) {
                first_iter_accesses++;
                first_iter_time += impl_->cache_hierarchy[0].miss_latency;
            }
        }
        
        analysis.first_iteration_time = first_iter_time;
        
        // Steady state - account for cache warmup
        std::chrono::microseconds steady_time{0};
        size_t steady_accesses = 0;
        
        for (const auto& access : loop_accesses) {
            if (access.loop_iteration > 0) {
                steady_accesses++;
                
                // Estimate hit probability based on working set
                double hit_prob = analysis.fits_in_cache ? 0.9 : 
                    (1.0 - static_cast<double>(analysis.working_set_size) / 
                     impl_->cache_hierarchy[0].size_bytes);
                
                hit_prob = std::max(0.0, std::min(1.0, hit_prob));
                
                auto hit_time = impl_->cache_hierarchy[0].hit_latency;
                auto miss_time = impl_->cache_hierarchy[0].miss_latency;
                
                steady_time += std::chrono::microseconds(
                    static_cast<int64_t>(hit_prob * hit_time.count() + 
                                       (1.0 - hit_prob) * miss_time.count())
                );
            }
        }
        
        if (steady_accesses > 0) {
            analysis.steady_state_time = steady_time / 
                (steady_accesses / first_iter_accesses); // Per iteration
        }
    }
    
    // Count iterations
    uint32_t max_iteration = 0;
    for (const auto& access : loop_accesses) {
        max_iteration = std::max(max_iteration, access.loop_iteration);
    }
    analysis.iteration_count = max_iteration + 1;
    
    return analysis;
}

CacheWCETAnalyzer::HierarchicalCacheEffect CacheWCETAnalyzer::analyzeHierarchicalEffects() const {
    HierarchicalCacheEffect effects;
    
    // Analyze inclusion/exclusion properties
    for (size_t i = 0; i < impl_->cache_hierarchy.size() - 1; ++i) {
        const auto& upper_cache = impl_->cache_hierarchy[i];
        const auto& lower_cache = impl_->cache_hierarchy[i + 1];
        
        if (lower_cache.is_inclusive) {
            // Inclusive: data in upper cache must be in lower cache
            // Benefit: simpler coherence, no back-invalidation
            effects.inclusion_benefit[lower_cache.type] = 0.1; // 10% benefit
        } else {
            // Exclusive: data in upper cache cannot be in lower cache
            // Penalty: more complex replacement, potential ping-pong
            effects.exclusion_penalty[lower_cache.type] = 0.15; // 15% penalty
        }
        
        // Check for bottlenecks (upper cache miss penalty > lower cache size allows)
        auto upper_miss_rate = 1.0 - (effects.inclusion_benefit[upper_cache.type] + 0.8);
        auto lower_bandwidth = lower_cache.size_bytes / lower_cache.miss_latency.count();
        auto upper_demand = upper_cache.size_bytes * upper_miss_rate / 
                           upper_cache.miss_latency.count();
        
        if (upper_demand > lower_bandwidth) {
            effects.bottleneck_pairs.push_back({upper_cache.type, lower_cache.type});
        }
    }
    
    // Calculate hierarchical miss penalty
    std::chrono::microseconds total_penalty{0};
    for (const auto& config : impl_->cache_hierarchy) {
        total_penalty += config.miss_latency;
    }
    effects.hierarchical_miss_penalty = total_penalty;
    
    return effects;
}

CacheWCETAnalyzer::CachePartitioningScheme CacheWCETAnalyzer::optimizeCachePartitioning(
    const std::map<std::string, std::vector<MemoryAccessPattern>>& task_traces,
    const std::map<std::string, std::chrono::microseconds>& task_deadlines) const {
    
    CachePartitioningScheme scheme;
    
    if (impl_->cache_hierarchy.empty()) return scheme;
    
    const auto& l1_cache = impl_->cache_hierarchy[0];
    size_t total_ways = l1_cache.associativity;
    size_t way_size = l1_cache.size_bytes / total_ways;
    
    // Calculate each task's cache demand
    std::map<std::string, size_t> task_working_sets;
    std::map<std::string, double> task_miss_rates;
    
    for (const auto& [task_name, trace] : task_traces) {
        std::set<uintptr_t> unique_addresses;
        for (const auto& access : trace) {
            unique_addresses.insert(access.address & ~(l1_cache.line_size_bytes - 1));
        }
        
        task_working_sets[task_name] = unique_addresses.size() * l1_cache.line_size_bytes;
        
        // Estimate miss rate based on working set
        double miss_rate = 0.0;
        if (task_working_sets[task_name] > l1_cache.size_bytes) {
            miss_rate = 1.0 - static_cast<double>(l1_cache.size_bytes) / 
                       task_working_sets[task_name];
        }
        task_miss_rates[task_name] = miss_rate;
    }
    
    // Allocate ways proportionally to criticality and working set
    std::vector<std::pair<std::string, double>> task_priorities;
    
    for (const auto& [task_name, deadline] : task_deadlines) {
        double priority = 1.0 / deadline.count(); // Inverse of deadline
        priority *= (1.0 + task_miss_rates[task_name]); // Weight by miss rate
        task_priorities.push_back({task_name, priority});
    }
    
    // Sort by priority
    std::sort(task_priorities.begin(), task_priorities.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    
    // Allocate ways
    size_t remaining_ways = total_ways;
    
    for (const auto& [task_name, priority] : task_priorities) {
        if (remaining_ways == 0) break;
        
        // Calculate desired ways based on working set
        size_t desired_ways = (task_working_sets[task_name] + way_size - 1) / way_size;
        size_t allocated_ways = std::min(desired_ways, remaining_ways);
        
        // Ensure critical tasks get at least one way
        if (allocated_ways == 0 && remaining_ways > 0) {
            allocated_ways = 1;
        }
        
        scheme.task_way_allocation[task_name] = allocated_ways;
        scheme.task_cache_allocation[task_name] = allocated_ways * way_size;
        remaining_ways -= allocated_ways;
    }
    
    // Calculate utilization
    size_t total_allocated = 0;
    for (const auto& [task, ways] : scheme.task_way_allocation) {
        total_allocated += ways;
    }
    scheme.overall_utilization = static_cast<double>(total_allocated) / total_ways;
    
    // Check if timing requirements are met
    scheme.meets_timing_requirements = true;
    
    for (const auto& [task_name, trace] : task_traces) {
        auto wcet = computeCacheAwareWCET(trace);
        if (wcet > task_deadlines.at(task_name)) {
            scheme.meets_timing_requirements = false;
            break;
        }
    }
    
    return scheme;
}

std::chrono::microseconds CacheWCETAnalyzer::computeCacheRelatedPreemptionDelay(
    const std::string& preempted_task,
    const std::string& preempting_task) const {
    
    // Cache-Related Preemption Delay (CRPD) calculation
    
    if (impl_->cache_hierarchy.empty()) {
        return std::chrono::microseconds{0};
    }
    
    const auto& l1_cache = impl_->cache_hierarchy[0];
    
    // Estimate useful cache blocks (UCB) for preempted task
    // Simplified: assume 50% of cache contains useful data
    size_t useful_blocks = (l1_cache.size_bytes / l1_cache.line_size_bytes) / 2;
    
    // Estimate evicting cache blocks (ECB) for preempting task  
    // Simplified: assume preempting task uses 30% of cache
    size_t evicting_blocks = (l1_cache.size_bytes / l1_cache.line_size_bytes) * 3 / 10;
    
    // CRPD = min(UCB, ECB) * miss_penalty
    size_t affected_blocks = std::min(useful_blocks, evicting_blocks);

    return affected_blocks * l1_cache.miss_latency;
}

std::vector<CacheWCETAnalyzer::TimingAnomaly> CacheWCETAnalyzer::detectTimingAnomalies() const {
    std::vector<TimingAnomaly> anomalies;
    
    // Detect domino effect: one miss causes cascade of misses
    std::map<size_t, std::vector<uintptr_t>> set_accesses;
    
    if (!impl_->cache_hierarchy.empty()) {
        const auto& cache = impl_->cache_hierarchy[0];
        
        for (const auto& access : impl_->memory_trace) {
            size_t set_index = calculateSetIndex(access.address, cache);
            set_accesses[set_index].push_back(access.address);
        }
        
        // Check for sets with high conflict
        for (const auto& [set_index, addresses] : set_accesses) {
            std::set<uintptr_t> unique_addresses(addresses.begin(), addresses.end());
            
            if (unique_addresses.size() > cache.associativity * 2) {
                TimingAnomaly anomaly;
                anomaly.type = TimingAnomaly::DOMINO_EFFECT;
                anomaly.description = "Set " + std::to_string(set_index) + 
                                    " has high conflict miss potential";
                anomaly.timing_impact = std::chrono::microseconds(
                    (unique_addresses.size() - cache.associativity) * 
                    cache.miss_latency.count()
                );
                anomaly.affected_addresses = std::vector<uintptr_t>(
                    unique_addresses.begin(), unique_addresses.end()
                );
                anomalies.push_back(anomaly);
            }
        }
        
        // Detect amplification effects
        // Look for critical addresses accessed multiple times
        std::map<uintptr_t, size_t> access_frequency;
        for (const auto& access : impl_->memory_trace) {
            access_frequency[access.address]++;
        }
        
        for (const auto& [addr, freq] : access_frequency) {
            if (freq > 100) { // High frequency access
                TimingAnomaly anomaly;
                anomaly.type = TimingAnomaly::AMPLIFICATION;
                anomaly.description = "Address 0x" + std::to_string(addr) + 
                                    " accessed " + std::to_string(freq) + " times";
                anomaly.timing_impact = std::chrono::microseconds(
                    freq * (cache.miss_latency.count() - cache.hit_latency.count())
                );
                anomaly.affected_addresses = {addr};
                anomalies.push_back(anomaly);
            }
        }
    }
    
    return anomalies;
}

void CacheWCETAnalyzer::simulateCacheAccess(const MemoryAccessPattern& access) {
    // Find appropriate cache
    CacheType cache_type = access.is_read ? CacheType::L1_DATA : CacheType::L1_DATA;
    
    auto config_it = std::find_if(impl_->cache_hierarchy.begin(),
                                  impl_->cache_hierarchy.end(),
                                  [cache_type](const auto& cfg) {
                                      return cfg.type == cache_type;
                                  });
    
    if (config_it == impl_->cache_hierarchy.end()) return;
    
    const auto& config = *config_it;
    auto& state = impl_->cache_states[cache_type];
    
    size_t set_index = calculateSetIndex(access.address, config);
    uintptr_t tag = calculateTag(access.address, config);
    
    // Check if hit
    bool hit = false;
    auto& set = state.sets[set_index];
    
    if (set.find(tag) != set.end()) {
        hit = true;
        
        // Update LRU
        if (config.replacement_policy == CacheReplacementPolicy::LRU) {
            state.age_counters[tag] = state.access_counter++;
        }
    } else {
        // Miss - need to evict if set is full
        if (set.size() >= config.associativity) {
            evictCacheLine(state, set_index, config);
        }
        
        // Insert new line
        set.insert(tag);
        state.age_counters[tag] = state.access_counter++;
        
        // Update miss statistics
        if (state.access_counter == 1) {
            impl_->miss_statistics[cache_type][CacheMissType::COMPULSORY]++;
        } else if (set.size() == config.associativity) {
            impl_->miss_statistics[cache_type][CacheMissType::CAPACITY]++;
        } else {
            impl_->miss_statistics[cache_type][CacheMissType::CONFLICT]++;
        }
    }
    
    // Update access statistics
    impl_->access_counts[cache_type][access.address]++;
}

CacheState CacheWCETAnalyzer::getCacheState(CacheType type) const {
    auto it = impl_->cache_states.find(type);
    if (it != impl_->cache_states.end()) {
        return it->second;
    }
    return CacheState();
}

void CacheWCETAnalyzer::resetCacheSimulation() {
    for (auto& [type, state] : impl_->cache_states) {
        for (auto& set : state.sets) {
            set.clear();
        }
        state.age_counters.clear();
        state.dirty_bits.clear();
        state.access_counter = 0;
    }
    
    impl_->access_counts.clear();
    impl_->miss_statistics.clear();
}

CacheWCETAnalyzer::CacheCertificationReport CacheWCETAnalyzer::generateCertificationReport() const {
    CacheCertificationReport report;
    
    // Perform comprehensive analysis
    report.analysis_results = analyzeWCET();
    report.detected_anomalies = detectTimingAnomalies();
    report.persistence_analysis = analyzeCachePersistence(impl_->memory_trace);
    
    // Calculate worst-case hit rate
    double min_hit_rate = 1.0;
    for (const auto& [cache_type, hit_rate] : report.analysis_results.hit_rates) {
        min_hit_rate = std::min(min_hit_rate, hit_rate);
    }
    report.worst_case_hit_rate = min_hit_rate;
    
    // Calculate pessimistic WCET (assume all NOT_CLASSIFIED as misses)
    report.pessimistic_wcet = report.analysis_results.wcet_with_cache;
    
    // Safety margins
    if (report.analysis_results.wcet_without_cache.count() > 0) {
        double improvement = static_cast<double>(
            report.analysis_results.wcet_without_cache.count() - 
            report.pessimistic_wcet.count()
        ) / report.analysis_results.wcet_without_cache.count();
        
        report.safety_margins["timing_improvement"] = improvement;
        report.safety_margins["hit_rate_margin"] = report.worst_case_hit_rate;
    }
    
    // Check predictability requirements
    report.meets_predictability_requirements = true;
    
    // Check for timing anomalies
    if (!report.detected_anomalies.empty()) {
        report.meets_predictability_requirements = false;
        report.certification_issues.push_back(
            "Timing anomalies detected: " + std::to_string(report.detected_anomalies.size())
        );
    }
    
    // Check hit rate threshold
    if (report.worst_case_hit_rate < 0.5) { // 50% minimum
        report.meets_predictability_requirements = false;
        report.certification_issues.push_back(
            "Worst-case hit rate below 50%: " + std::to_string(report.worst_case_hit_rate)
        );
    }
    
    // Check for excessive unclassified accesses
    size_t unclassified_count = 0;
    auto abstract_state = performAbstractInterpretation(impl_->memory_trace);
    
    for (const auto& [addr, classification] : abstract_state.address_classification) {
        if (classification == AbstractCacheState::NOT_CLASSIFIED) {
            unclassified_count++;
        }
    }
    
    if (unclassified_count > abstract_state.address_classification.size() / 4) {
        report.certification_issues.push_back(
            "Too many unclassified accesses: " + std::to_string(unclassified_count)
        );
    }
    
    return report;
}

CacheWCETAnalyzer::AdvancedCacheEffects CacheWCETAnalyzer::analyzeAdvancedEffects() const {
    AdvancedCacheEffects effects;
    
    // Analyze prefetching
    size_t sequential_accesses = 0;
    size_t total_accesses = impl_->memory_trace.size();
    
    for (size_t i = 1; i < impl_->memory_trace.size(); ++i) {
        const auto& prev = impl_->memory_trace[i-1];
        const auto& curr = impl_->memory_trace[i];
        
        // Check for sequential access pattern
        if (curr.address == prev.address + prev.size) {
            sequential_accesses++;
        }
    }
    
    effects.prefetch_accuracy = total_accesses > 0 ? 
        static_cast<double>(sequential_accesses) / total_accesses : 0.0;
    
    // Estimate prefetch benefit (simplified)
    if (!impl_->cache_hierarchy.empty()) {
        const auto& cache = impl_->cache_hierarchy[0];
        effects.prefetch_benefit = std::chrono::microseconds(
            static_cast<int64_t>(sequential_accesses * 
                               (cache.miss_latency.count() - cache.hit_latency.count()) * 
                               0.5) // 50% effective
        );
        
        // Prefetch pollution penalty
        effects.prefetch_pollution_penalty = std::chrono::microseconds(
            static_cast<int64_t>(sequential_accesses * 
                               cache.miss_latency.count() * 
                               0.1) // 10% misprediction
        );
    }
    
    // Write buffer analysis
    size_t write_count = 0;
    size_t consecutive_writes = 0;
    
    for (size_t i = 0; i < impl_->memory_trace.size(); ++i) {
        if (!impl_->memory_trace[i].is_read) {
            write_count++;
            
            if (i > 0 && !impl_->memory_trace[i-1].is_read) {
                consecutive_writes++;
            }
        }
    }
    
    // Estimate write buffer stalls
    const size_t WRITE_BUFFER_SIZE = 8;
    effects.write_buffer_stalls = consecutive_writes / WRITE_BUFFER_SIZE;
    
    if (!impl_->cache_hierarchy.empty()) {
        effects.write_buffer_delay = std::chrono::microseconds(
            effects.write_buffer_stalls * impl_->cache_hierarchy[0].hit_latency.count()
        );
    }
    
    // Bus utilization
    if (total_accesses > 0 && !impl_->cache_hierarchy.empty()) {
        const auto& cache = impl_->cache_hierarchy[0];
        double miss_rate = 1.0 - (effects.prefetch_accuracy * 0.8); // Simplified
        double bus_transfers = total_accesses * miss_rate;
        double bus_time = bus_transfers * cache.miss_latency.count();
        double total_time = total_accesses * cache.hit_latency.count();
        
        effects.bus_utilization = bus_time / total_time;
        effects.bus_contention_delay = std::chrono::microseconds(
            static_cast<int64_t>(bus_time * 0.2) // 20% contention overhead
        );
    }
    
    // TLB effects (simplified)
    const size_t PAGE_SIZE = 4096;
    std::set<uintptr_t> accessed_pages;
    
    for (const auto& access : impl_->memory_trace) {
        accessed_pages.insert(access.address / PAGE_SIZE);
    }
    
    const size_t TLB_SIZE = 64;
    if (accessed_pages.size() <= TLB_SIZE) {
        effects.tlb_hit_rate = 0.95; // High hit rate
    } else {
        effects.tlb_hit_rate = static_cast<double>(TLB_SIZE) / accessed_pages.size();
    }
    
    effects.tlb_miss_penalty = std::chrono::microseconds(
        static_cast<int64_t>((1.0 - effects.tlb_hit_rate) * total_accesses * 100)
    ); // 100us per TLB miss
    
    return effects;
}

CacheWCETAnalyzer::CacheOptimizationAdvice CacheWCETAnalyzer::recommendOptimizations() const {
    CacheOptimizationAdvice advice;
    
    // Analyze access patterns for optimization opportunities
    
    // 1. Padding recommendations to avoid conflicts
    if (!impl_->cache_hierarchy.empty()) {
        const auto& cache = impl_->cache_hierarchy[0];
        size_t cache_line_size = cache.line_size_bytes;
        size_t num_sets = cache.size_bytes / (cache_line_size * cache.associativity);
        
        // Find addresses that map to same set
        std::map<size_t, std::vector<uintptr_t>> set_conflicts;
        
        for (const auto& access : impl_->memory_trace) {
            size_t set_index = calculateSetIndex(access.address, cache);
            set_conflicts[set_index].push_back(access.address);
        }
        
        // Recommend padding for conflicting addresses
        for (const auto& [set_index, addresses] : set_conflicts) {
            if (addresses.size() > cache.associativity) {
                // Calculate padding to move to different set
                size_t padding = cache_line_size * num_sets;
                advice.padding_recommendations[addresses[0]] = padding;
                
                advice.code_restructuring_suggestions.push_back(
                    "Add " + std::to_string(padding) + " bytes padding after address 0x" +
                    std::to_string(addresses[0]) + " to reduce cache conflicts"
                );
            }
        }
    }
    
    // 2. Loop fusion candidates
    std::map<std::string, std::set<uintptr_t>> loop_working_sets;
    
    for (const auto& access : impl_->memory_trace) {
        if (!access.instruction_id.empty()) {
            loop_working_sets[access.instruction_id].insert(access.address);
        }
    }
    
    // Find loops with overlapping working sets
    for (auto it1 = loop_working_sets.begin(); it1 != loop_working_sets.end(); ++it1) {
        auto it2 = it1;
        ++it2;
        
        for (; it2 != loop_working_sets.end(); ++it2) {
            std::vector<uintptr_t> intersection;
            std::set_intersection(it1->second.begin(), it1->second.end(),
                                 it2->second.begin(), it2->second.end(),
                                 std::back_inserter(intersection));
            
            if (intersection.size() > it1->second.size() / 2) {
                advice.loop_fusion_candidates.push_back({it1->first, it2->first});
                advice.code_restructuring_suggestions.push_back(
                    "Consider fusing loops " + it1->first + " and " + it2->first +
                    " for better cache locality"
                );
            }
        }
    }
    
    // 3. Prefetch insertion points
    // Look for strided access patterns
    std::map<int64_t, size_t> stride_counts;
    
    for (size_t i = 1; i < impl_->memory_trace.size(); ++i) {
        int64_t stride = impl_->memory_trace[i].address - impl_->memory_trace[i-1].address;
        if (stride > 0 && stride < 4096) { // Reasonable stride
            stride_counts[stride]++;
        }
    }
    
    // Find dominant strides
    for (const auto& [stride, count] : stride_counts) {
        if (count > impl_->memory_trace.size() / 10) { // 10% of accesses
            advice.prefetch_insertion_points.push_back(
                "Insert prefetch with stride " + std::to_string(stride) + " bytes"
            );
        }
    }
    
    // Estimate improvement
    size_t optimizable_misses = 0;
    
    if (!impl_->cache_hierarchy.empty()) {
        auto result = analyzeWCET();
        for (const auto& [cache_type, misses] : result.total_misses) {
            optimizable_misses += misses / 4; // Assume 25% reduction possible
        }
        
        advice.expected_improvement = 0.25 * result.wcet_improvement_ratio;
    }
    
    return advice;
}

size_t CacheWCETAnalyzer::calculateSetIndex(uintptr_t address, 
                                           const CacheConfiguration& config) const {
    size_t num_sets = config.size_bytes / (config.line_size_bytes * config.associativity);
    size_t set_bits = 0;
    size_t temp = num_sets - 1;
    while (temp > 0) {
        set_bits++;
        temp >>= 1;
    }
    
    size_t line_offset_bits = 0;
    temp = config.line_size_bytes - 1;
    while (temp > 0) {
        line_offset_bits++;
        temp >>= 1;
    }
    
    uintptr_t set_mask = (1ULL << set_bits) - 1;
    return (address >> line_offset_bits) & set_mask;
}

uintptr_t CacheWCETAnalyzer::calculateTag(uintptr_t address, 
                                         const CacheConfiguration& config) const {
    size_t num_sets = config.size_bytes / (config.line_size_bytes * config.associativity);
    size_t set_bits = 0;
    size_t temp = num_sets - 1;
    while (temp > 0) {
        set_bits++;
        temp >>= 1;
    }
    
    size_t line_offset_bits = 0;
    temp = config.line_size_bytes - 1;
    while (temp > 0) {
        line_offset_bits++;
        temp >>= 1;
    }
    
    return address >> (line_offset_bits + set_bits);
}

bool CacheWCETAnalyzer::isAddressInCache(uintptr_t address, const CacheState& state,
                                        const CacheConfiguration& config) const {
    size_t set_index = calculateSetIndex(address, config);
    uintptr_t tag = calculateTag(address, config);
    
    if (set_index < state.sets.size()) {
        return state.sets[set_index].find(tag) != state.sets[set_index].end();
    }
    
    return false;
}

void CacheWCETAnalyzer::updateAbstractState(AbstractCacheState& state,
                                           const MemoryAccessPattern& access) const {
    // Update classification based on access pattern
    auto it = state.address_classification.find(access.address);
    
    if (it == state.address_classification.end()) {
        // First access
        state.address_classification[access.address] = AbstractCacheState::FIRST_MISS;
    } else {
        // Subsequent access - check if it can be cached
        // This is simplified - real implementation would track conflicts
        if (it->second == AbstractCacheState::FIRST_MISS) {
            it->second = AbstractCacheState::ALWAYS_HIT;
        }
    }
    
    // Update loop state
    if (access.loop_iteration > 0) {
        state.loop_carried_state[access.instruction_id].insert(access.address);
    }
}

CacheWCETAnalyzer::AbstractCacheState::Classification 
CacheWCETAnalyzer::classifyAccess(uintptr_t address, 
                                 const AbstractCacheState& state) const {
    auto it = state.address_classification.find(address);
    if (it != state.address_classification.end()) {
        return it->second;
    }
    return AbstractCacheState::NOT_CLASSIFIED;
}

std::chrono::microseconds CacheWCETAnalyzer::calculateAccessTime(
    const MemoryAccessPattern& access,
    const AbstractCacheState& cache_state) const {
    
    if (impl_->cache_hierarchy.empty()) {
        return std::chrono::microseconds{100}; // Default memory latency
    }
    
    const auto& cache = impl_->cache_hierarchy[0];
    auto classification = classifyAccess(access.address, cache_state);
    
    switch (classification) {
        case AbstractCacheState::ALWAYS_HIT:
            return cache.hit_latency;
            
        case AbstractCacheState::ALWAYS_MISS:
        case AbstractCacheState::FIRST_MISS:
            return cache.miss_latency;
            
        case AbstractCacheState::NOT_CLASSIFIED:
        default:
            // Pessimistic assumption
            return cache.miss_latency;
    }
}

void CacheWCETAnalyzer::evictCacheLine(CacheState& state, size_t set_index,
                                      const CacheConfiguration& config) {
    auto& set = state.sets[set_index];
    
    if (set.empty()) return;
    
    uintptr_t victim_tag = 0;
    
    switch (config.replacement_policy) {
        case CacheReplacementPolicy::LRU: {
            // Find least recently used
            uint64_t min_age = UINT64_MAX;
            for (const auto& tag : set) {
                auto age_it = state.age_counters.find(tag);
                if (age_it != state.age_counters.end() && age_it->second < min_age) {
                    min_age = age_it->second;
                    victim_tag = tag;
                }
            }
            break;
        }
        
        case CacheReplacementPolicy::FIFO: {
            // Remove first element (oldest)
            victim_tag = *set.begin();
            break;
        }
        
        case CacheReplacementPolicy::RANDOM: {
            // Random selection
            auto it = set.begin();
            std::advance(it, rand() % set.size());
            victim_tag = *it;
            break;
        }
        
        default:
            // Default to FIFO
            victim_tag = *set.begin();
    }
    
    // Remove victim
    set.erase(victim_tag);
    state.age_counters.erase(victim_tag);
    
    // Handle write-back if needed
    if (config.write_policy == CacheWritePolicy::WRITE_BACK) {
        auto dirty_it = state.dirty_bits.find(victim_tag);
        if (dirty_it != state.dirty_bits.end() && dirty_it->second) {
            // Would trigger write-back here
            state.dirty_bits.erase(dirty_it);
        }
    }
}

void CacheWCETAnalyzer::updateCacheLine(CacheState& state, uintptr_t address,
                                       const CacheConfiguration& config) {
    size_t set_index = calculateSetIndex(address, config);
    uintptr_t tag = calculateTag(address, config);
    
    auto& set = state.sets[set_index];
    
    // Check if already in cache
    if (set.find(tag) != set.end()) {
        // Hit - update age for LRU
        if (config.replacement_policy == CacheReplacementPolicy::LRU) {
            state.age_counters[tag] = state.access_counter++;
        }
    } else {
        // Miss - need to insert
        if (set.size() >= config.associativity) {
            evictCacheLine(state, set_index, config);
        }
        
        set.insert(tag);
        state.age_counters[tag] = state.access_counter++;
    }
}

// InstructionCacheAnalyzer implementation
struct InstructionCacheAnalyzer::Impl {
    std::map<std::string, std::vector<InstructionBlock>> control_flow_graph;
    CacheConfiguration icache_config;
};

InstructionCacheAnalyzer::InstructionCacheAnalyzer() : impl_(std::make_unique<Impl>()) {
    // Default I-cache configuration
    impl_->icache_config.type = CacheType::L1_INSTRUCTION;
    impl_->icache_config.size_bytes = 32 * 1024; // 32KB
    impl_->icache_config.line_size_bytes = 64;
    impl_->icache_config.associativity = 8;
    impl_->icache_config.replacement_policy = CacheReplacementPolicy::LRU;
    impl_->icache_config.hit_latency = std::chrono::microseconds(1);
    impl_->icache_config.miss_latency = std::chrono::microseconds(100);
}

InstructionCacheAnalyzer::~InstructionCacheAnalyzer() = default;

void InstructionCacheAnalyzer::setControlFlowGraph(
    const std::map<std::string, std::vector<InstructionBlock>>& cfg) {
    impl_->control_flow_graph = cfg;
}

InstructionCacheAnalyzer::ICacheAnalysis InstructionCacheAnalyzer::analyzeInstructionCache(
    const std::vector<std::string>& execution_trace) const {
    
    ICacheAnalysis analysis;
    
    // Track cache state
    CacheState cache_state;
    size_t num_sets = impl_->icache_config.size_bytes / 
                     (impl_->icache_config.line_size_bytes * impl_->icache_config.associativity);
    cache_state.sets.resize(num_sets);
    
    // Process execution trace
    std::map<std::string, uint64_t> function_accesses;
    std::map<std::string, uint64_t> function_hits;
    
    for (const auto& func_name : execution_trace) {
        auto cfg_it = impl_->control_flow_graph.find(func_name);
        if (cfg_it == impl_->control_flow_graph.end()) continue;
        
        function_accesses[func_name]++;
        
        // Check each block in function
        for (const auto& block : cfg_it->second) {
            // Check if block is in cache
            bool all_lines_hit = true;
            
            for (uintptr_t addr = block.start_address; 
                 addr < block.start_address + block.size; 
                 addr += impl_->icache_config.line_size_bytes) {
                
                size_t set_index = (addr / impl_->icache_config.line_size_bytes) % num_sets;
                uintptr_t tag = addr / (impl_->icache_config.line_size_bytes * num_sets);
                
                if (cache_state.sets[set_index].find(tag) == cache_state.sets[set_index].end()) {
                    all_lines_hit = false;
                    
                    // Add to cache
                    if (cache_state.sets[set_index].size() >= impl_->icache_config.associativity) {
                        // Evict oldest (FIFO for simplicity)
                        cache_state.sets[set_index].erase(cache_state.sets[set_index].begin());
                    }
                    cache_state.sets[set_index].insert(tag);
                    
                    analysis.total_fetch_time += impl_->icache_config.miss_latency;
                } else {
                    analysis.total_fetch_time += impl_->icache_config.hit_latency;
                }
            }
            
            if (all_lines_hit) {
                function_hits[func_name]++;
            }
            
            // Track hot blocks
            if (block.execution_count > 1000) {
                analysis.hot_blocks.push_back(block);
            }
        }
    }
    
    // Calculate hit rates
    for (const auto& [func, accesses] : function_accesses) {
        if (accesses > 0) {
            analysis.function_hit_rates[func] = 
                static_cast<double>(function_hits[func]) / accesses;
        }
    }
    
    // Find conflicting functions
    std::map<size_t, std::set<std::string>> set_usage;
    
    for (const auto& [func_name, blocks] : impl_->control_flow_graph) {
        for (const auto& block : blocks) {
            size_t set_index = (block.start_address / impl_->icache_config.line_size_bytes) % num_sets;
            set_usage[set_index].insert(func_name);
        }
    }
    
    for (const auto& [set_index, functions] : set_usage) {
        if (functions.size() > impl_->icache_config.associativity) {
            for (const auto& func : functions) {
                analysis.cache_conflicting_functions.insert(func);
            }
        }
    }
    
    // Calculate locality scores
    // Spatial: consecutive accesses to nearby addresses
    size_t spatial_hits = 0;
    for (size_t i = 1; i < execution_trace.size(); ++i) {
        if (execution_trace[i] == execution_trace[i-1]) {
            spatial_hits++;
        }
    }
    analysis.spatial_locality_score = execution_trace.size() > 1 ?
        static_cast<double>(spatial_hits) / (execution_trace.size() - 1) : 0.0;
    
    // Temporal: reuse of same functions
    std::set<std::string> unique_functions(execution_trace.begin(), execution_trace.end());
    analysis.temporal_locality_score = execution_trace.size() > 0 ?
        1.0 - (static_cast<double>(unique_functions.size()) / execution_trace.size()) : 0.0;
    
    return analysis;
}

std::chrono::microseconds InstructionCacheAnalyzer::computePathICacheCost(
    const std::vector<std::string>& function_sequence) const {
    
    auto analysis = analyzeInstructionCache(function_sequence);
    return std::chrono::duration_cast<std::chrono::microseconds>(analysis.total_fetch_time);
}

// DataCacheAnalyzer implementation
struct DataCacheAnalyzer::Impl {
    std::vector<DataStructure> data_structures;
    CacheConfiguration dcache_config;
};

DataCacheAnalyzer::DataCacheAnalyzer() : impl_(std::make_unique<Impl>()) {
    // Default D-cache configuration
    impl_->dcache_config.type = CacheType::L1_DATA;
    impl_->dcache_config.size_bytes = 32 * 1024; // 32KB
    impl_->dcache_config.line_size_bytes = 64;
    impl_->dcache_config.associativity = 8;
    impl_->dcache_config.replacement_policy = CacheReplacementPolicy::LRU;
    impl_->dcache_config.write_policy = CacheWritePolicy::WRITE_BACK;
    impl_->dcache_config.hit_latency = std::chrono::microseconds(1);
    impl_->dcache_config.miss_latency = std::chrono::microseconds(100);
}

DataCacheAnalyzer::~DataCacheAnalyzer() = default;

void DataCacheAnalyzer::registerDataStructure(const DataStructure& structure) {
    impl_->data_structures.push_back(structure);
}

DataCacheAnalyzer::DCacheAnalysis DataCacheAnalyzer::analyzeDataCache(
    const std::vector<MemoryAccessPattern>& data_accesses) const {
    
    DCacheAnalysis analysis;
    
    // Map addresses to data structures
    std::map<std::string, std::vector<const MemoryAccessPattern*>> structure_accesses;
    
    for (const auto& access : data_accesses) {
        for (const auto& structure : impl_->data_structures) {
            if (access.address >= structure.base_address &&
                access.address < structure.base_address + structure.size) {
                structure_accesses[structure.name].push_back(&access);
                break;
            }
        }
    }
    
    // Analyze each data structure
    for (const auto& [struct_name, accesses] : structure_accesses) {
        if (accesses.empty()) continue;
        
        // Find the data structure
        auto struct_it = std::find_if(impl_->data_structures.begin(),
                                     impl_->data_structures.end(),
                                     [&struct_name](const auto& s) {
                                         return s.name == struct_name;
                                     });
        
        if (struct_it == impl_->data_structures.end()) continue;
        
        // Calculate working set
        std::set<uintptr_t> unique_cache_lines;
        for (const auto* access : accesses) {
            uintptr_t cache_line = access->address / impl_->dcache_config.line_size_bytes;
            unique_cache_lines.insert(cache_line);
        }
        
        analysis.working_set_sizes[struct_name] = 
            unique_cache_lines.size() * impl_->dcache_config.line_size_bytes;
        
        // Estimate hit rate based on access pattern
        double hit_rate = 0.0;
        
        if (struct_it->access_pattern == "sequential") {
            // Sequential access has good spatial locality
            hit_rate = 0.9;
        } else if (struct_it->access_pattern == "strided") {
            // Strided access depends on stride vs cache line size
            size_t stride = struct_it->element_size;
            if (stride <= impl_->dcache_config.line_size_bytes) {
                hit_rate = 0.7; // Some spatial locality
            } else {
                hit_rate = 0.3; // Poor locality
            }
        } else { // random
            // Random access has poor locality
            if (analysis.working_set_sizes[struct_name] <= impl_->dcache_config.size_bytes) {
                hit_rate = 0.5; // Fits in cache
            } else {
                hit_rate = 0.1; // Doesn't fit
            }
        }
        
        analysis.structure_hit_rates[struct_name] = hit_rate;
        
        // Calculate access time
        size_t hits = static_cast<size_t>(accesses.size() * hit_rate);
        size_t misses = accesses.size() - hits;
        
        analysis.total_access_time +=
            std::chrono::microseconds(hits * impl_->dcache_config.hit_latency.count() +
                                   misses * impl_->dcache_config.miss_latency.count());
    }
    
    // Find aliasing pairs (structures that map to same cache sets)
    for (size_t i = 0; i < impl_->data_structures.size(); ++i) {
        for (size_t j = i + 1; j < impl_->data_structures.size(); ++j) {
            const auto& struct1 = impl_->data_structures[i];
            const auto& struct2 = impl_->data_structures[j];
            
            // Check if they alias (simplified check)
            size_t set1 = (struct1.base_address / impl_->dcache_config.line_size_bytes) %
                         (impl_->dcache_config.size_bytes / 
                          (impl_->dcache_config.line_size_bytes * impl_->dcache_config.associativity));
            size_t set2 = (struct2.base_address / impl_->dcache_config.line_size_bytes) %
                         (impl_->dcache_config.size_bytes / 
                          (impl_->dcache_config.line_size_bytes * impl_->dcache_config.associativity));
            
            if (set1 == set2) {
                analysis.aliasing_pairs.push_back({struct1.name, struct2.name});
            }
        }
    }
    
    // Calculate pollution factor (how much one structure evicts others)
    if (!analysis.working_set_sizes.empty()) {
        size_t total_working_set = 0;
        for (const auto& [name, size] : analysis.working_set_sizes) {
            total_working_set += size;
        }
        
        analysis.cache_pollution_factor = 
            static_cast<double>(total_working_set) / impl_->dcache_config.size_bytes;
    }
    
    return analysis;
}

std::map<std::string, size_t> DataCacheAnalyzer::computeOptimalPadding() const {
    std::map<std::string, size_t> padding_recommendations;
    
    size_t cache_line_size = impl_->dcache_config.line_size_bytes;
    size_t num_sets = impl_->dcache_config.size_bytes / 
                     (cache_line_size * impl_->dcache_config.associativity);
    
    // Check each pair of data structures
    for (size_t i = 0; i < impl_->data_structures.size(); ++i) {
        const auto& struct1 = impl_->data_structures[i];
        
        for (size_t j = i + 1; j < impl_->data_structures.size(); ++j) {
            const auto& struct2 = impl_->data_structures[j];
            
            // Check if they conflict
            size_t set1 = (struct1.base_address / cache_line_size) % num_sets;
            size_t set2 = (struct2.base_address / cache_line_size) % num_sets;
            
            if (set1 == set2) {
                // Calculate padding to move struct2 to different set
                size_t padding = cache_line_size * num_sets;
                
                // Ensure padding doesn't create new conflicts
                size_t new_set = ((struct2.base_address + padding) / cache_line_size) % num_sets;
                if (new_set != set1) {
                    padding_recommendations[struct2.name] = padding;
                }
            }
        }
    }
    
    return padding_recommendations;
}

std::vector<std::string> DataCacheAnalyzer::recommendDataLayout() const {
    std::vector<std::string> recommendations;
    
    // Sort structures by access pattern for better cache utilization
    std::vector<const DataStructure*> sorted_structures;
    for (const auto& structure : impl_->data_structures) {
        sorted_structures.push_back(&structure);
    }
    
    // Sort: sequential first, then strided, then random
    std::sort(sorted_structures.begin(), sorted_structures.end(),
              [](const DataStructure* a, const DataStructure* b) {
                  if (a->access_pattern == "sequential" && b->access_pattern != "sequential")
                      return true;
                  if (a->access_pattern != "sequential" && b->access_pattern == "sequential")
                      return false;
                  if (a->access_pattern == "strided" && b->access_pattern == "random")
                      return true;
                  return false;
              });
    
    // Generate layout recommendations
    recommendations.push_back("Recommended data structure layout order:");
    
    uintptr_t current_address = 0x10000000; // Base address
    
    for (const auto* structure : sorted_structures) {
        // Align to cache line
        current_address = (current_address + impl_->dcache_config.line_size_bytes - 1) &
                         ~(impl_->dcache_config.line_size_bytes - 1);
        
        recommendations.push_back(structure->name + " at 0x" + 
                                std::to_string(current_address) + 
                                " (access pattern: " + structure->access_pattern + ")");
        
        current_address += structure->size;
        
        // Add padding to avoid conflicts with frequently accessed structures
        if (structure->access_pattern == "sequential") {
            current_address += impl_->dcache_config.line_size_bytes * 
                              (impl_->dcache_config.size_bytes / 
                               (impl_->dcache_config.line_size_bytes * 
                                impl_->dcache_config.associativity));
            recommendations.push_back("  Add padding to avoid cache conflicts");
        }
    }
    
    return recommendations;
}

} // namespace performance
} // namespace autopilot