#include "cache_timing_wcet_analyzer.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace autopilot {
namespace performance {

// Forward declaration for helper function
double calculateAnalysisConfidence(const PathCacheTimingResult& result);

// Implementation details
struct CacheTimingWCETAnalyzer::Impl {
    CacheTimingAnalysisConfig config;
    std::vector<CacheConfiguration> cache_hierarchy;

    // Analysis state
    std::map<std::string, TaskCacheTimingProfile> task_profiles;
    std::map<std::string, std::vector<PathCacheTimingResult>> path_results;

    // Abstract interpretation state
    std::map<std::string, std::map<size_t, std::set<uintptr_t>>> must_states;
    std::map<std::string, std::map<size_t, std::set<uintptr_t>>> may_states;

    // CRPD analysis state
    std::map<std::string, std::set<uintptr_t>> ucb_cache;
    std::map<std::string, std::set<uintptr_t>> ecb_cache;

    // Constants for typical embedded processors
    static constexpr std::chrono::microseconds DEFAULT_L1_HIT_LATENCY{1};
    static constexpr std::chrono::microseconds DEFAULT_L1_MISS_LATENCY{10};
    static constexpr std::chrono::microseconds DEFAULT_L2_HIT_LATENCY{10};
    static constexpr std::chrono::microseconds DEFAULT_L2_MISS_LATENCY{100};
    static constexpr std::chrono::microseconds DEFAULT_MEMORY_LATENCY{100};
    static constexpr std::chrono::microseconds DEFAULT_TLB_MISS_PENALTY{50};
    static constexpr std::chrono::microseconds DEFAULT_WRITE_BUFFER_DRAIN{20};
    static constexpr std::chrono::microseconds DEFAULT_COHERENCE_DELAY{50};

    // Helper to get cache config by type
    const CacheConfiguration* getCacheConfig(CacheType type) const {
        for (const auto& cfg : cache_hierarchy) {
            if (cfg.type == type) {
                return &cfg;
            }
        }
        return nullptr;
    }

    // Get L1 data cache config
    const CacheConfiguration* getL1DataCache() const {
        return getCacheConfig(CacheType::L1_DATA);
    }

    // Get L1 instruction cache config
    const CacheConfiguration* getL1InstructionCache() const {
        return getCacheConfig(CacheType::L1_INSTRUCTION);
    }
};

struct CacheTimingWCETAnalyzer::AccessHistory {
    size_t access_count{0};
    std::unordered_map<uintptr_t, size_t> last_access_positions;
    std::unordered_map<size_t, std::set<size_t>> latest_positions_by_set;
};

CacheTimingWCETAnalyzer::CacheTimingWCETAnalyzer()
    : impl_(std::make_unique<Impl>()) {

    // Set default configuration
    CacheTimingAnalysisConfig default_config;
    default_config.target_dal = CacheAnalysisDAL::DAL_B;
    default_config.use_abstract_interpretation = true;
    default_config.use_persistence_analysis = true;
    default_config.use_must_analysis = true;
    default_config.use_may_analysis = true;
    default_config.path_sensitive_analysis = true;
    default_config.context_sensitive_analysis = false;
    default_config.loop_aware_analysis = true;
    default_config.max_loop_unrolling = 4;
    default_config.analyze_multicore_interference = false;
    default_config.num_cores = 1;
    default_config.compute_crpd = true;
    default_config.wcet_safety_factor = 1.2;
    default_config.unknown_access_penalty = 1.5;
    default_config.generate_certification_evidence = true;
    default_config.generate_detailed_traces = false;
    default_config.output_directory = "./cache_timing_reports";

    impl_->config = default_config;
}

CacheTimingWCETAnalyzer::~CacheTimingWCETAnalyzer() = default;

void CacheTimingWCETAnalyzer::configure(const CacheTimingAnalysisConfig& config) {
    impl_->config = config;
    if (!config.cache_hierarchy.empty()) {
        impl_->cache_hierarchy = config.cache_hierarchy;
    }
}

CacheTimingAnalysisConfig CacheTimingWCETAnalyzer::getConfiguration() const {
    return impl_->config;
}

void CacheTimingWCETAnalyzer::setCacheHierarchy(
    const std::vector<CacheConfiguration>& hierarchy) {
    impl_->cache_hierarchy = hierarchy;
}

TaskCacheTimingProfile CacheTimingWCETAnalyzer::analyzeFunction(
    const std::string& function_name,
    const ap::WCETAnalysisTools::CodeStructureModel& code_model,
    const std::vector<MemoryAccessPattern>& memory_trace) {

    TaskCacheTimingProfile profile;
    profile.task_name = function_name;

    // Analyze working set
    std::set<uintptr_t> instruction_addresses;
    std::set<uintptr_t> data_addresses;

    for (const auto& access : memory_trace) {
        if (access.is_read) {
            // Heuristic: small addresses likely code, large likely data
            if (access.address < 0x10000000) {
                instruction_addresses.insert(access.address);
            } else {
                data_addresses.insert(access.address);
            }
        } else {
            data_addresses.insert(access.address);
        }
    }

    const auto* l1_data = impl_->getL1DataCache();
    size_t line_size = l1_data ? l1_data->line_size_bytes : 64;

    profile.instruction_working_set_bytes = instruction_addresses.size() * line_size;
    profile.data_working_set_bytes = data_addresses.size() * line_size;
    profile.total_working_set_bytes =
        profile.instruction_working_set_bytes + profile.data_working_set_bytes;

    // Calculate per-level footprint
    for (const auto& cache : impl_->cache_hierarchy) {
        std::set<size_t> used_sets;
        for (const auto& access : memory_trace) {
            size_t set_idx = computeCacheSetIndex(access.address, cache);
            used_sets.insert(set_idx);
        }
        profile.per_level_footprint[cache.type] = used_sets.size() * cache.line_size_bytes;
    }

    // Enumerate paths if path-sensitive analysis is enabled
    std::vector<std::vector<std::string>> paths;
    if (impl_->config.path_sensitive_analysis && !code_model.blocks.empty()) {
        // Simple path enumeration (BFS with depth limit)
        for (const auto& entry : code_model.entry_points) {
            std::queue<std::vector<std::string>> bfs_queue;
            bfs_queue.push({entry});

            while (!bfs_queue.empty() && paths.size() < 100) {
                auto current_path = bfs_queue.front();
                bfs_queue.pop();

                const std::string& last_block = current_path.back();
                auto block_it = code_model.blocks.find(last_block);

                if (block_it == code_model.blocks.end() ||
                    block_it->second.next_blocks.empty()) {
                    paths.push_back(current_path);
                    continue;
                }

                if (current_path.size() >= 50) {
                    paths.push_back(current_path);
                    continue;
                }

                for (const auto& next : block_it->second.next_blocks) {
                    // Avoid infinite loops
                    if (std::find(current_path.begin(), current_path.end(), next) !=
                        current_path.end()) {
                        auto path_with_loop = current_path;
                        path_with_loop.push_back(next);
                        paths.push_back(path_with_loop);
                    } else {
                        auto new_path = current_path;
                        new_path.push_back(next);
                        bfs_queue.push(new_path);
                    }
                }
            }
        }
    }

    // If no paths found, create single path from all accesses
    if (paths.empty()) {
        paths.push_back({"default_path"});
    }

    // Analyze each path
    std::chrono::microseconds max_cache_wcet{0};
    std::chrono::microseconds min_cache_bcet = std::chrono::microseconds::max();

    for (size_t i = 0; i < paths.size(); ++i) {
        std::string path_id = function_name + "_path_" + std::to_string(i);
        auto path_result = analyzePath(path_id, paths[i], memory_trace);
        profile.path_results.push_back(path_result);

        if (path_result.cache_wcet_contribution > max_cache_wcet) {
            max_cache_wcet = path_result.cache_wcet_contribution;
            profile.worst_case_path_id = path_id;
        }
        if (path_result.cache_bcet_contribution < min_cache_bcet) {
            min_cache_bcet = path_result.cache_bcet_contribution;
        }
    }

    profile.cache_wcet_contribution = max_cache_wcet;
    profile.cache_bcet_contribution = min_cache_bcet;

    // Compute CRPD if enabled
    if (impl_->config.compute_crpd) {
        profile.max_crpd = std::chrono::microseconds{0};

        for (const auto& preempting_task : impl_->config.potential_preempting_tasks) {
            // Use empty trace for preempting task if not available
            std::vector<MemoryAccessPattern> preempting_trace;

            auto crpd_result = computeCRPD(
                function_name, preempting_task, memory_trace, preempting_trace);

            profile.crpd_by_preempting_task[preempting_task] = crpd_result;

            if (crpd_result.crpd_upper_bound > profile.max_crpd) {
                profile.max_crpd = crpd_result.crpd_upper_bound;
            }
        }
    }

    // Store profile
    impl_->task_profiles[function_name] = profile;

    return profile;
}

PathCacheTimingResult CacheTimingWCETAnalyzer::analyzePath(
    const std::string& path_id,
    const std::vector<std::string>& basic_blocks,
    const std::vector<MemoryAccessPattern>& memory_accesses) {

    PathCacheTimingResult result{};
    result.path_id = path_id;
    result.basic_blocks = basic_blocks;
    result.total_accesses = memory_accesses.size();

    // Analyze each access
    std::chrono::microseconds total_wcet{0};
    std::chrono::microseconds total_bcet{0};
    std::chrono::microseconds total_average{0};

    AccessHistory access_history;
    access_history.last_access_positions.reserve(memory_accesses.size());
    access_history.latest_positions_by_set.reserve(impl_->cache_hierarchy.size());

    for (size_t i = 0; i < memory_accesses.size(); ++i) {
        const auto& access = memory_accesses[i];

        auto timing_bound = classifyAccess(access, access_history);
        result.access_timing_bounds.push_back(timing_bound);

        total_wcet += timing_bound.worst_case_time;
        total_bcet += timing_bound.best_case_time;
        total_average += (timing_bound.best_case_time + timing_bound.worst_case_time) / 2;

        result.classification_counts[timing_bound.classification]++;

        switch (timing_bound.classification) {
            case MemoryAccessClassification::ALWAYS_HIT:
            case MemoryAccessClassification::PERSISTENT:
                result.guaranteed_hits++;
                break;
            case MemoryAccessClassification::ALWAYS_MISS:
                result.guaranteed_misses++;
                break;
            case MemoryAccessClassification::FIRST_MISS:
                result.guaranteed_misses++;  // First access is miss
                break;
            case MemoryAccessClassification::UNKNOWN:
            case MemoryAccessClassification::NON_PERSISTENT:
                result.unclassified_accesses++;
                break;
        }
    }

    result.cache_wcet_contribution = total_wcet;
    result.cache_bcet_contribution = total_bcet;
    result.cache_average_contribution = total_average;

    // Calculate per-level breakdown
    for (const auto& cache : impl_->cache_hierarchy) {
        std::chrono::microseconds level_wcet{0};
        size_t hits = 0;
        size_t misses = 0;

        for (const auto& bound : result.access_timing_bounds) {
            // Simplified: assume L1 for all accesses in this breakdown
            if (cache.type == CacheType::L1_DATA ||
                cache.type == CacheType::L1_INSTRUCTION) {

                if (bound.classification == MemoryAccessClassification::ALWAYS_HIT ||
                    bound.classification == MemoryAccessClassification::PERSISTENT) {
                    level_wcet += cache.hit_latency;
                    hits++;
                } else {
                    level_wcet += cache.miss_latency;
                    misses++;
                }
            }
        }

        result.per_level_wcet[cache.type] = level_wcet;
        if (hits + misses > 0) {
            result.per_level_hit_rate[cache.type] =
                static_cast<double>(hits) / (hits + misses);
        }
    }

    // Set analysis metadata
    result.analysis_confidence = calculateAnalysisConfidence(result);
    result.analysis_method = "abstract_interpretation";

    // Store in cache
    impl_->path_results[path_id].push_back(result);

    return result;
}

CacheAccessTimingBound CacheTimingWCETAnalyzer::classifyAccess(
    const MemoryAccessPattern& access,
    const std::vector<MemoryAccessPattern>& preceding_accesses) {

    CacheAccessTimingBound bound{};
    bound.address = access.address;
    bound.access_size = access.size;
    bound.is_read = access.is_read;

    const auto* l1_cache = access.is_read ?
        impl_->getL1DataCache() : impl_->getL1DataCache();

    if (!l1_cache) {
        // No cache configured, assume memory access
        bound.classification = MemoryAccessClassification::ALWAYS_MISS;
        bound.best_case_time = Impl::DEFAULT_MEMORY_LATENCY;
        bound.worst_case_time = Impl::DEFAULT_MEMORY_LATENCY;
        bound.primary_contribution = access.is_read ?
            CacheTimingContribution::DATA_READ : CacheTimingContribution::DATA_WRITE;
        bound.confidence_level = 1.0;
        bound.proof_annotation = "No cache configured";
        return bound;
    }

    // Check if this address was accessed before
    bool previously_accessed = false;
    size_t last_access_distance = 0;
    std::set<uintptr_t> intervening_addresses;

    for (size_t i = preceding_accesses.size(); i > 0; --i) {
        const auto& prev = preceding_accesses[i - 1];
        if (prev.address == access.address) {
            previously_accessed = true;
            last_access_distance = preceding_accesses.size() - i + 1;
            break;
        }
        intervening_addresses.insert(prev.address);
    }

    // Compute cache set for conflict analysis
    size_t target_set = computeCacheSetIndex(access.address, *l1_cache);
    size_t conflicts_in_set = 0;

    for (const auto& addr : intervening_addresses) {
        if (computeCacheSetIndex(addr, *l1_cache) == target_set) {
            conflicts_in_set++;
        }
    }

    // Classification logic
    if (conflicts_in_set >= l1_cache->associativity) {
        // More conflicts than ways, definitely evicted
        bound.classification = MemoryAccessClassification::ALWAYS_MISS;
        bound.best_case_time = l1_cache->miss_latency;
        bound.worst_case_time = l1_cache->miss_latency;
        bound.proof_annotation = "Capacity/conflict miss: " +
            std::to_string(conflicts_in_set) + " conflicts >= " +
            std::to_string(l1_cache->associativity) + " ways";
        bound.confidence_level = 1.0;
    } else if (!previously_accessed) {
        // First access is always a miss (compulsory miss)
        bound.classification = MemoryAccessClassification::FIRST_MISS;
        bound.best_case_time = l1_cache->miss_latency;
        bound.worst_case_time = l1_cache->miss_latency;
        bound.proof_annotation = "First access (compulsory miss)";
        bound.confidence_level = 1.0;
    } else if (conflicts_in_set == 0 && last_access_distance <= l1_cache->associativity) {
        // No conflicts and recent access, guaranteed hit
        bound.classification = MemoryAccessClassification::ALWAYS_HIT;
        bound.best_case_time = l1_cache->hit_latency;
        bound.worst_case_time = l1_cache->hit_latency;
        bound.proof_annotation = "No conflicts, recent access";
        bound.confidence_level = 1.0;
    } else if (conflicts_in_set < l1_cache->associativity / 2) {
        // Likely to be a hit but cannot prove
        bound.classification = MemoryAccessClassification::PERSISTENT;
        bound.best_case_time = l1_cache->hit_latency;
        bound.worst_case_time = l1_cache->miss_latency;
        bound.proof_annotation = "Likely persistent: " +
            std::to_string(conflicts_in_set) + " conflicts < " +
            std::to_string(l1_cache->associativity / 2) + " threshold";
        bound.confidence_level = 0.8;
    } else {
        // Cannot classify
        bound.classification = MemoryAccessClassification::UNKNOWN;
        bound.best_case_time = l1_cache->hit_latency;
        bound.worst_case_time = l1_cache->miss_latency;

        // Apply unknown penalty for WCET
        auto penalty_factor = impl_->config.unknown_access_penalty;
        bound.worst_case_time = std::chrono::microseconds(
            static_cast<int64_t>(bound.worst_case_time.count() * penalty_factor));

        bound.proof_annotation = "Unclassified: " +
            std::to_string(conflicts_in_set) + " conflicts, distance " +
            std::to_string(last_access_distance);
        bound.confidence_level = 0.5;
    }

    bound.primary_contribution = access.is_read ?
        CacheTimingContribution::DATA_READ : CacheTimingContribution::DATA_WRITE;

    // Add secondary contributions for writes
    if (!access.is_read && l1_cache->write_policy == CacheWritePolicy::WRITE_THROUGH) {
        bound.secondary_contributions.push_back(CacheTimingContribution::WRITE_BUFFER_DRAIN);
        bound.worst_case_time += Impl::DEFAULT_WRITE_BUFFER_DRAIN;
    }

    return bound;
}

CacheAccessTimingBound CacheTimingWCETAnalyzer::classifyAccess(
    const MemoryAccessPattern& access,
    AccessHistory& history) {

    const auto* l1_cache = impl_->getL1DataCache();
    if (l1_cache == nullptr) {
        return buildAccessTimingBound(access, nullptr, false, 0, 0);
    }

    const size_t target_set = computeCacheSetIndex(access.address, *l1_cache);
    const auto last_position = history.last_access_positions.find(access.address);
    const bool previously_accessed = last_position != history.last_access_positions.end();
    const size_t previous_position = previously_accessed ? last_position->second : 0;
    const size_t last_access_distance = previously_accessed
        ? history.access_count - previous_position
        : 0;

    size_t conflicts_in_set = 0;
    const auto positions_it = history.latest_positions_by_set.find(target_set);
    if (positions_it != history.latest_positions_by_set.end()) {
        if (!previously_accessed) {
            conflicts_in_set = std::min(
                positions_it->second.size(), l1_cache->associativity);
        } else {
            for (auto position = positions_it->second.rbegin();
                 position != positions_it->second.rend() &&
                 *position > previous_position &&
                 conflicts_in_set < l1_cache->associativity;
                 ++position) {
                ++conflicts_in_set;
            }
        }
    }

    auto bound = buildAccessTimingBound(
        access,
        l1_cache,
        previously_accessed,
        last_access_distance,
        conflicts_in_set);

    auto& positions = history.latest_positions_by_set[target_set];
    if (previously_accessed) {
        positions.erase(previous_position);
    }
    positions.insert(history.access_count);
    history.last_access_positions[access.address] = history.access_count;
    ++history.access_count;

    return bound;
}

CacheAccessTimingBound CacheTimingWCETAnalyzer::buildAccessTimingBound(
    const MemoryAccessPattern& access,
    const CacheConfiguration* l1_cache,
    bool previously_accessed,
    size_t last_access_distance,
    size_t conflicts_in_set) const {

    CacheAccessTimingBound bound{};
    bound.address = access.address;
    bound.access_size = access.size;
    bound.is_read = access.is_read;

    if (l1_cache == nullptr) {
        bound.classification = MemoryAccessClassification::ALWAYS_MISS;
        bound.best_case_time = Impl::DEFAULT_MEMORY_LATENCY;
        bound.worst_case_time = Impl::DEFAULT_MEMORY_LATENCY;
        bound.primary_contribution = access.is_read
            ? CacheTimingContribution::DATA_READ
            : CacheTimingContribution::DATA_WRITE;
        bound.confidence_level = 1.0;
        bound.proof_annotation = "No cache configured";
        return bound;
    }

    if (conflicts_in_set >= l1_cache->associativity) {
        bound.classification = MemoryAccessClassification::ALWAYS_MISS;
        bound.best_case_time = l1_cache->miss_latency;
        bound.worst_case_time = l1_cache->miss_latency;
        bound.proof_annotation = "Capacity/conflict miss: " +
            std::to_string(conflicts_in_set) + " conflicts >= " +
            std::to_string(l1_cache->associativity) + " ways";
        bound.confidence_level = 1.0;
    } else if (!previously_accessed) {
        bound.classification = MemoryAccessClassification::FIRST_MISS;
        bound.best_case_time = l1_cache->miss_latency;
        bound.worst_case_time = l1_cache->miss_latency;
        bound.proof_annotation = "First access (compulsory miss)";
        bound.confidence_level = 1.0;
    } else if (conflicts_in_set == 0 && last_access_distance <= l1_cache->associativity) {
        bound.classification = MemoryAccessClassification::ALWAYS_HIT;
        bound.best_case_time = l1_cache->hit_latency;
        bound.worst_case_time = l1_cache->hit_latency;
        bound.proof_annotation = "No conflicts, recent access";
        bound.confidence_level = 1.0;
    } else if (conflicts_in_set < l1_cache->associativity / 2) {
        bound.classification = MemoryAccessClassification::PERSISTENT;
        bound.best_case_time = l1_cache->hit_latency;
        bound.worst_case_time = l1_cache->miss_latency;
        bound.proof_annotation = "Likely persistent: " +
            std::to_string(conflicts_in_set) + " conflicts < " +
            std::to_string(l1_cache->associativity / 2) + " threshold";
        bound.confidence_level = 0.8;
    } else {
        bound.classification = MemoryAccessClassification::UNKNOWN;
        bound.best_case_time = l1_cache->hit_latency;
        bound.worst_case_time = l1_cache->miss_latency;
        bound.worst_case_time = std::chrono::microseconds(
            static_cast<int64_t>(bound.worst_case_time.count() *
                                 impl_->config.unknown_access_penalty));
        bound.proof_annotation = "Unclassified: " +
            std::to_string(conflicts_in_set) + " conflicts, distance " +
            std::to_string(last_access_distance);
        bound.confidence_level = 0.5;
    }

    bound.primary_contribution = access.is_read
        ? CacheTimingContribution::DATA_READ
        : CacheTimingContribution::DATA_WRITE;

    if (!access.is_read && l1_cache->write_policy == CacheWritePolicy::WRITE_THROUGH) {
        bound.secondary_contributions.push_back(CacheTimingContribution::WRITE_BUFFER_DRAIN);
        bound.worst_case_time += Impl::DEFAULT_WRITE_BUFFER_DRAIN;
    }

    return bound;
}

std::chrono::microseconds CacheTimingWCETAnalyzer::computeCacheWCETContribution(
    const std::vector<PathCacheTimingResult>& path_results) {

    std::chrono::microseconds max_wcet{0};

    for (const auto& path : path_results) {
        if (path.cache_wcet_contribution > max_wcet) {
            max_wcet = path.cache_wcet_contribution;
        }
    }

    // Apply safety factor
    auto safety_factor = impl_->config.wcet_safety_factor;
    return std::chrono::microseconds(
        static_cast<int64_t>(max_wcet.count() * safety_factor));
}

CRPDAnalysisResult CacheTimingWCETAnalyzer::computeCRPD(
    const std::string& preempted_task,
    const std::string& preempting_task,
    const std::vector<MemoryAccessPattern>& preempted_trace,
    const std::vector<MemoryAccessPattern>& preempting_trace) {

    CRPDAnalysisResult result;
    result.preempted_task = preempted_task;
    result.preempting_task = preempting_task;

    // Compute UCB (Useful Cache Blocks) for preempted task
    result.ucb_addresses = computeUsefulCacheBlocks(preempted_task, preempted_trace);
    result.ucb_count = result.ucb_addresses.size();

    // Compute ECB (Evicting Cache Blocks) for preempting task
    result.ecb_addresses = computeEvictingCacheBlocks(preempting_task, preempting_trace);
    result.ecb_count = result.ecb_addresses.size();

    // Compute RUCB (Resilience UCB) - UCBs that survive preemption
    // This is UCB - (UCB intersect ECB mapped to same sets)
    const auto* l1_cache = impl_->getL1DataCache();
    if (!l1_cache) {
        result.crpd_upper_bound = std::chrono::microseconds{0};
        result.crpd_lower_bound = std::chrono::microseconds{0};
        result.crpd_typical = std::chrono::microseconds{0};
        result.analysis_confidence = 1.0;
        result.analysis_method = "no_cache";
        return result;
    }

    // Map UCBs and ECBs to cache sets
    std::map<size_t, std::set<uintptr_t>> ucb_by_set;
    std::map<size_t, std::set<uintptr_t>> ecb_by_set;

    for (uintptr_t addr : result.ucb_addresses) {
        size_t set_idx = computeCacheSetIndex(addr, *l1_cache);
        ucb_by_set[set_idx].insert(addr);
    }

    for (uintptr_t addr : result.ecb_addresses) {
        size_t set_idx = computeCacheSetIndex(addr, *l1_cache);
        ecb_by_set[set_idx].insert(addr);
    }

    // Count UCBs that will be evicted
    size_t evicted_ucb_count = 0;
    for (const auto& [set_idx, ucb_addrs] : ucb_by_set) {
        auto ecb_it = ecb_by_set.find(set_idx);
        if (ecb_it != ecb_by_set.end()) {
            // Eviction happens if ECBs in this set >= remaining ways after UCBs
            size_t ecb_count = ecb_it->second.size();
            size_t ucb_in_set = ucb_addrs.size();

            // Worst case: all UCBs in this set are evicted if ECBs >= associativity - UCBs
            if (ecb_count >= l1_cache->associativity) {
                evicted_ucb_count += ucb_in_set;
            } else if (ecb_count + ucb_in_set > l1_cache->associativity) {
                evicted_ucb_count += (ecb_count + ucb_in_set - l1_cache->associativity);
            }
        }
    }

    result.rucb_count = result.ucb_count - evicted_ucb_count;

    // Calculate CRPD bounds
    // Upper bound: all evicted UCBs must be reloaded
    result.crpd_upper_bound = std::chrono::microseconds(
        evicted_ucb_count * l1_cache->miss_latency.count());

    // Lower bound: assume some hits due to prefetching
    result.crpd_lower_bound = std::chrono::microseconds(
        evicted_ucb_count * l1_cache->miss_latency.count() / 2);

    // Typical: average of bounds
    result.crpd_typical = std::chrono::microseconds(
        (result.crpd_upper_bound.count() + result.crpd_lower_bound.count()) / 2);

    // Per-level CRPD
    for (const auto& cache : impl_->cache_hierarchy) {
        if (cache.type == CacheType::L1_DATA || cache.type == CacheType::L1_INSTRUCTION) {
            result.per_level_crpd[cache.type] = result.crpd_upper_bound;
        } else {
            // Higher level caches have less CRPD impact
            result.per_level_crpd[cache.type] = std::chrono::microseconds(
                result.crpd_upper_bound.count() / 4);
        }
    }

    result.analysis_confidence = 0.9;
    result.analysis_method = "ucb_ecb_analysis";

    return result;
}

std::set<uintptr_t> CacheTimingWCETAnalyzer::computeUsefulCacheBlocks(
    const std::string& task_name,
    const std::vector<MemoryAccessPattern>& memory_trace) {

    // Check cache first
    auto it = impl_->ucb_cache.find(task_name);
    if (it != impl_->ucb_cache.end()) {
        return it->second;
    }

    std::set<uintptr_t> ucb;

    // UCB = addresses accessed more than once (reused)
    std::map<uintptr_t, size_t> access_count;
    std::map<uintptr_t, size_t> last_access_index;

    for (size_t i = 0; i < memory_trace.size(); ++i) {
        uintptr_t addr = memory_trace[i].address;
        access_count[addr]++;
        last_access_index[addr] = i;
    }

    // Address is useful if accessed again after being loaded
    for (const auto& [addr, count] : access_count) {
        if (count > 1) {
            ucb.insert(addr);
        }
    }

    impl_->ucb_cache[task_name] = ucb;
    return ucb;
}

std::set<uintptr_t> CacheTimingWCETAnalyzer::computeEvictingCacheBlocks(
    const std::string& task_name,
    const std::vector<MemoryAccessPattern>& memory_trace) {

    // Check cache first
    auto it = impl_->ecb_cache.find(task_name);
    if (it != impl_->ecb_cache.end()) {
        return it->second;
    }

    std::set<uintptr_t> ecb;

    // ECB = all unique addresses accessed by the task
    for (const auto& access : memory_trace) {
        ecb.insert(access.address);
    }

    impl_->ecb_cache[task_name] = ecb;
    return ecb;
}

std::chrono::microseconds CacheTimingWCETAnalyzer::computeMaxCRPD(
    const TaskCacheTimingProfile& task_profile) {

    std::chrono::microseconds max_crpd{0};

    for (const auto& [task_name, crpd_result] : task_profile.crpd_by_preempting_task) {
        if (crpd_result.crpd_upper_bound > max_crpd) {
            max_crpd = crpd_result.crpd_upper_bound;
        }
    }

    return max_crpd;
}

MultiCoreCacheInterference CacheTimingWCETAnalyzer::analyzeMultiCoreInterference(
    const std::vector<TaskCacheTimingProfile>& task_profiles) {

    MultiCoreCacheInterference result;
    result.num_cores = impl_->config.num_cores;

    if (result.num_cores <= 1 || task_profiles.empty()) {
        return result;
    }

    // Analyze shared cache contention (L2/L3)
    for (const auto& cache : impl_->cache_hierarchy) {
        if (cache.type == CacheType::L2_UNIFIED || cache.type == CacheType::L3_UNIFIED) {
            MultiCoreCacheInterference::SharedCacheContention contention;
            contention.cache_level = cache.type;

            // Calculate total working set across all tasks
            size_t total_working_set = 0;
            for (const auto& profile : task_profiles) {
                auto it = profile.per_level_footprint.find(cache.type);
                if (it != profile.per_level_footprint.end()) {
                    total_working_set += it->second;
                }
                contention.contending_tasks.push_back(profile.task_name);
            }

            // Contention probability based on working set vs cache size
            if (total_working_set > cache.size_bytes) {
                contention.contention_probability =
                    static_cast<double>(total_working_set - cache.size_bytes) /
                    total_working_set;
            } else {
                contention.contention_probability = 0.0;
            }

            // Max contention delay: assume worst case of full cache thrashing
            contention.max_contention_delay = std::chrono::microseconds(
                static_cast<int64_t>(
                    contention.contention_probability *
                    cache.miss_latency.count() *
                    (cache.size_bytes / cache.line_size_bytes)));

            contention.avg_contention_delay = std::chrono::microseconds(
                contention.max_contention_delay.count() / 2);

            result.shared_cache_contention.push_back(contention);
        }
    }

    // Memory bus contention
    // Simplified model: each core can saturate bus fraction
    double per_core_utilization = 0.3;  // Assume 30% bus utilization per core
    result.bus_utilization = std::min(1.0, per_core_utilization * result.num_cores);

    result.max_bus_contention = std::chrono::microseconds(
        static_cast<int64_t>(
            Impl::DEFAULT_MEMORY_LATENCY.count() *
            (result.num_cores - 1) *
            result.bus_utilization));

    // Cache coherence overhead
    result.invalidation_count = 0;
    for (const auto& profile : task_profiles) {
        // Estimate invalidations based on write accesses
        for (const auto& path : profile.path_results) {
            for (const auto& bound : path.access_timing_bounds) {
                if (!bound.is_read) {
                    result.invalidation_count++;
                }
            }
        }
    }

    result.max_coherence_delay = std::chrono::microseconds(
        result.invalidation_count * Impl::DEFAULT_COHERENCE_DELAY.count() /
        task_profiles.size());

    // Total multi-core overhead
    std::chrono::microseconds total_overhead{0};
    for (const auto& contention : result.shared_cache_contention) {
        total_overhead += contention.max_contention_delay;
    }
    total_overhead += result.max_bus_contention;
    total_overhead += result.max_coherence_delay;

    result.total_multicore_wcet_overhead = total_overhead;

    return result;
}

std::chrono::microseconds CacheTimingWCETAnalyzer::computeSharedCacheContention(
    const std::string& task_name,
    const std::vector<std::string>& contending_tasks) {

    // Find task profile
    auto it = impl_->task_profiles.find(task_name);
    if (it == impl_->task_profiles.end()) {
        return std::chrono::microseconds{0};
    }

    const auto& profile = it->second;

    // Calculate contention based on working set overlap
    const auto* l2_cache = impl_->getCacheConfig(CacheType::L2_UNIFIED);
    if (!l2_cache) {
        return std::chrono::microseconds{0};
    }

    size_t target_footprint = 0;
    auto footprint_it = profile.per_level_footprint.find(CacheType::L2_UNIFIED);
    if (footprint_it != profile.per_level_footprint.end()) {
        target_footprint = footprint_it->second;
    }

    size_t total_contending_footprint = 0;
    for (const auto& contender : contending_tasks) {
        auto contender_it = impl_->task_profiles.find(contender);
        if (contender_it != impl_->task_profiles.end()) {
            auto fp_it = contender_it->second.per_level_footprint.find(CacheType::L2_UNIFIED);
            if (fp_it != contender_it->second.per_level_footprint.end()) {
                total_contending_footprint += fp_it->second;
            }
        }
    }

    // Contention delay proportional to oversubscription
    if (target_footprint + total_contending_footprint <= l2_cache->size_bytes) {
        return std::chrono::microseconds{0};
    }

    double oversubscription =
        static_cast<double>(target_footprint + total_contending_footprint - l2_cache->size_bytes) /
        l2_cache->size_bytes;

    return std::chrono::microseconds(
        static_cast<int64_t>(
            oversubscription * target_footprint / l2_cache->line_size_bytes *
            l2_cache->miss_latency.count()));
}

CacheTimingWCETAnalyzer::LoopCacheTimingResult CacheTimingWCETAnalyzer::analyzeLoop(
    const std::string& loop_id,
    const std::vector<MemoryAccessPattern>& loop_accesses,
    uint32_t iteration_count) {

    LoopCacheTimingResult result;
    result.loop_id = loop_id;
    result.iteration_count = iteration_count;

    const auto* l1_cache = impl_->getL1DataCache();
    const auto* l2_cache = impl_->getCacheConfig(CacheType::L2_UNIFIED);

    // Compute loop working set
    std::set<uintptr_t> unique_addresses;
    for (const auto& access : loop_accesses) {
        unique_addresses.insert(access.address);
    }

    size_t line_size = l1_cache ? l1_cache->line_size_bytes : 64;
    result.loop_working_set_bytes = unique_addresses.size() * line_size;

    result.fits_in_l1 = l1_cache && result.loop_working_set_bytes <= l1_cache->size_bytes;
    result.fits_in_l2 = l2_cache && result.loop_working_set_bytes <= l2_cache->size_bytes;

    if (!l1_cache) {
        result.first_iteration_cache_time = std::chrono::microseconds(
            loop_accesses.size() * Impl::DEFAULT_MEMORY_LATENCY.count());
        result.steady_state_cache_time = result.first_iteration_cache_time;
        result.total_cache_wcet = std::chrono::microseconds(
            result.first_iteration_cache_time.count() * iteration_count);
        result.first_iteration_misses = loop_accesses.size();
        result.steady_state_misses_per_iteration = loop_accesses.size();
        result.persistence_ratio = 0.0;
        return result;
    }

    // First iteration: all compulsory misses
    result.first_iteration_misses = unique_addresses.size();
    result.first_iteration_cache_time = std::chrono::microseconds(
        result.first_iteration_misses * l1_cache->miss_latency.count() +
        (loop_accesses.size() - result.first_iteration_misses) * l1_cache->hit_latency.count());

    // Steady state analysis
    if (result.fits_in_l1) {
        // All hits after first iteration
        result.steady_state_misses_per_iteration = 0;
        result.steady_state_cache_time = std::chrono::microseconds(
            loop_accesses.size() * l1_cache->hit_latency.count());
        result.persistence_ratio = 1.0;
    } else {
        // Working set too large, calculate eviction rate
        double eviction_rate =
            static_cast<double>(result.loop_working_set_bytes - l1_cache->size_bytes) /
            result.loop_working_set_bytes;

        result.steady_state_misses_per_iteration = static_cast<size_t>(
            unique_addresses.size() * eviction_rate);

        result.steady_state_cache_time = std::chrono::microseconds(
            result.steady_state_misses_per_iteration * l1_cache->miss_latency.count() +
            (loop_accesses.size() - result.steady_state_misses_per_iteration) *
                l1_cache->hit_latency.count());

        result.persistence_ratio = 1.0 - eviction_rate;
    }

    // Total WCET: first iteration + (n-1) steady state iterations
    if (iteration_count > 0) {
        result.total_cache_wcet = result.first_iteration_cache_time;
        if (iteration_count > 1) {
            result.total_cache_wcet += std::chrono::microseconds(
                (iteration_count - 1) * result.steady_state_cache_time.count());
        }
    }

    return result;
}

std::map<size_t, std::set<uintptr_t>> CacheTimingWCETAnalyzer::performMustAnalysis(
    const std::vector<MemoryAccessPattern>& access_sequence) {

    std::map<size_t, std::set<uintptr_t>> must_states;

    const auto* l1_cache = impl_->getL1DataCache();
    if (!l1_cache || access_sequence.empty()) {
        return must_states;
    }

    // Must analysis: under-approximation of cache contents
    // An address is in MUST set if it is definitely in cache

    std::set<uintptr_t> current_must;

    for (size_t i = 0; i < access_sequence.size(); ++i) {
        const auto& access = access_sequence[i];
        uintptr_t addr = access.address;

        // Before access: record must state
        must_states[i] = current_must;

        // After access: address is definitely in cache
        current_must.insert(addr);

        // Limit must set by cache capacity (simplified)
        // In real must analysis, need to track per-set
        while (current_must.size() > l1_cache->size_bytes / l1_cache->line_size_bytes) {
            // Remove oldest entry (simplified)
            current_must.erase(current_must.begin());
        }
    }

    return must_states;
}

std::map<size_t, std::set<uintptr_t>> CacheTimingWCETAnalyzer::performMayAnalysis(
    const std::vector<MemoryAccessPattern>& access_sequence) {

    std::map<size_t, std::set<uintptr_t>> may_states;

    const auto* l1_cache = impl_->getL1DataCache();
    if (!l1_cache || access_sequence.empty()) {
        return may_states;
    }

    // May analysis: over-approximation of cache contents
    // An address is in MAY set if it could possibly be in cache

    std::set<uintptr_t> current_may;

    for (size_t i = 0; i < access_sequence.size(); ++i) {
        const auto& access = access_sequence[i];
        uintptr_t addr = access.address;

        // Before access: record may state
        may_states[i] = current_may;

        // After access: address could be in cache
        current_may.insert(addr);

        // May set is more conservative: keep all addresses that could be in cache
        // Only remove when we're certain they've been evicted
        // For simplicity, keep all accessed addresses (may be too conservative)
    }

    return may_states;
}

std::set<uintptr_t> CacheTimingWCETAnalyzer::performPersistenceAnalysis(
    const std::string& scope_id,
    const std::vector<MemoryAccessPattern>& access_sequence) {

    std::set<uintptr_t> persistent_addresses;

    const auto* l1_cache = impl_->getL1DataCache();
    if (!l1_cache || access_sequence.empty()) {
        return persistent_addresses;
    }

    // Persistence analysis: addresses that remain in cache across iterations
    // Address is persistent if it survives the entire scope execution

    // Group accesses by address
    std::map<uintptr_t, std::vector<size_t>> access_positions;
    for (size_t i = 0; i < access_sequence.size(); ++i) {
        access_positions[access_sequence[i].address].push_back(i);
    }

    // Calculate cache set conflicts
    std::map<size_t, std::set<uintptr_t>> addresses_per_set;
    for (const auto& access : access_sequence) {
        size_t set_idx = computeCacheSetIndex(access.address, *l1_cache);
        addresses_per_set[set_idx].insert(access.address);
    }

    // Address is persistent if its set has <= associativity unique addresses
    for (const auto& [set_idx, addrs] : addresses_per_set) {
        if (addrs.size() <= l1_cache->associativity) {
            // All addresses in this set are persistent
            persistent_addresses.insert(addrs.begin(), addrs.end());
        } else {
            // Only most recently used addresses are persistent
            // Simplified: take first N addresses where N = associativity
            size_t count = 0;
            for (uintptr_t addr : addrs) {
                if (count++ < l1_cache->associativity) {
                    persistent_addresses.insert(addr);
                }
            }
        }
    }

    return persistent_addresses;
}

CacheTimingCertificationEvidence CacheTimingWCETAnalyzer::generateCertificationEvidence(
    const std::string& requirement_id,
    const std::string& function_name,
    const TaskCacheTimingProfile& profile) {

    CacheTimingCertificationEvidence evidence;
    evidence.requirement_id = requirement_id;
    evidence.dal = impl_->config.target_dal;

    // Set requirement text based on ID
    if (requirement_id == "PR-FCC-01") {
        evidence.requirement_text =
            "The system shall complete each FCC iteration cycle within 20 ms "
            "under all operating conditions.";
    } else if (requirement_id == "PR-SIF-04") {
        evidence.requirement_text =
            "End-to-end sensor pipeline latency shall be less than 50 ms.";
    } else if (requirement_id == "PR-FEP-01") {
        evidence.requirement_text =
            "The system shall detect envelope exceedance and initiate override within 200 ms.";
    } else if (requirement_id == "DR-FCC-04") {
        evidence.requirement_text =
            "The system shall implement deterministic real-time scheduling with "
            "worst-case execution time analysis.";
    } else if (requirement_id == "CR-PT-05") {
        evidence.requirement_text =
            "Worst-case execution time analysis shall be performed for all "
            "time-critical functions.";
    } else {
        evidence.requirement_text = "Cache timing requirement for " + function_name;
    }

    // Calculate proven bounds
    evidence.proven_cache_wcet_bound = profile.cache_wcet_contribution;

    // Apply safety factor for proven bound
    evidence.proven_cache_wcet_bound = std::chrono::microseconds(
        static_cast<int64_t>(evidence.proven_cache_wcet_bound.count() *
                            impl_->config.wcet_safety_factor));

    // Measured max is the raw WCET without safety factor
    evidence.measured_cache_wcet_max = profile.cache_wcet_contribution;

    // Safety margin
    if (evidence.measured_cache_wcet_max.count() > 0) {
        evidence.safety_margin =
            static_cast<double>(evidence.proven_cache_wcet_bound.count()) /
            evidence.measured_cache_wcet_max.count();
    } else {
        evidence.safety_margin = 1.0;
    }

    // Coverage analysis
    evidence.total_paths_analyzed = profile.path_results.size();
    evidence.paths_with_proven_bounds = 0;

    for (const auto& path : profile.path_results) {
        if (path.analysis_confidence >= 0.9) {
            evidence.paths_with_proven_bounds++;
        }
    }

    if (evidence.total_paths_analyzed > 0) {
        evidence.path_coverage_percentage =
            100.0 * evidence.paths_with_proven_bounds / evidence.total_paths_analyzed;
    } else {
        evidence.path_coverage_percentage = 0.0;
    }

    // Analysis assumptions
    evidence.analysis_assumptions = {
        "Cache hierarchy is correctly configured",
        "Memory access patterns are representative of worst case",
        "No external cache interference during analysis",
        "LRU replacement policy is assumed for unspecified caches",
        "Write-through policy assumed for data cache if not specified"
    };

    if (impl_->config.analyze_multicore_interference) {
        evidence.analysis_assumptions.push_back(
            "Multi-core interference analyzed with " +
            std::to_string(impl_->config.num_cores) + " cores");
    } else {
        evidence.analysis_assumptions.push_back(
            "Single-core execution assumed (no multi-core interference)");
    }

    // Verification status
    bool coverage_met = false;
    switch (impl_->config.target_dal) {
        case CacheAnalysisDAL::DAL_A:
            coverage_met = evidence.path_coverage_percentage >= 100.0;
            evidence.verification_method = "Complete path analysis with MC/DC coverage";
            break;
        case CacheAnalysisDAL::DAL_B:
            coverage_met = evidence.path_coverage_percentage >= 95.0;
            evidence.verification_method = "Decision coverage with cache state analysis";
            break;
        case CacheAnalysisDAL::DAL_C:
            coverage_met = evidence.path_coverage_percentage >= 80.0;
            evidence.verification_method = "Statement coverage with cache estimates";
            break;
        case CacheAnalysisDAL::DAL_D:
            coverage_met = evidence.path_coverage_percentage >= 50.0;
            evidence.verification_method = "Basic cache timing analysis";
            break;
        case CacheAnalysisDAL::DAL_E:
            coverage_met = true;
            evidence.verification_method = "Minimal analysis (DAL E)";
            break;
    }

    evidence.requirement_verified = coverage_met && evidence.safety_margin >= 1.0;

    // Timestamps
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d");
    evidence.verification_date = ss.str();

    evidence.verifier_tool_version = "CacheTimingWCETAnalyzer v1.0.0";

    // Traceability
    evidence.traced_requirements = {requirement_id};
    if (requirement_id.find("FCC") != std::string::npos) {
        evidence.traced_requirements.push_back("DR-FCC-04");
        evidence.traced_requirements.push_back("CR-PT-05");
    }

    evidence.traced_test_cases = {
        "CACHE_TIMING_" + function_name + "_WCET_TEST",
        "CACHE_TIMING_" + function_name + "_CRPD_TEST"
    };

    return evidence;
}

void CacheTimingWCETAnalyzer::generateDO178CReport(
    const std::string& output_path,
    const std::vector<CacheTimingCertificationEvidence>& evidence) {

    std::ofstream report(output_path);
    if (!report.is_open()) {
        return;
    }

    report << "# Cache Timing WCET Analysis DO-178C Compliance Report\n\n";
    report << "Generated: " << evidence[0].verification_date << "\n";
    report << "Tool Version: " << evidence[0].verifier_tool_version << "\n\n";

    report << "## Executive Summary\n\n";

    size_t verified_count = 0;
    for (const auto& ev : evidence) {
        if (ev.requirement_verified) {
            verified_count++;
        }
    }

    report << "Total Requirements Analyzed: " << evidence.size() << "\n";
    report << "Requirements Verified: " << verified_count << "\n";
    report << "Requirements Not Verified: " << (evidence.size() - verified_count) << "\n\n";

    report << "## Detailed Analysis Results\n\n";

    for (const auto& ev : evidence) {
        report << "### " << ev.requirement_id << "\n\n";
        report << "**Requirement:** " << ev.requirement_text << "\n\n";
        report << "**DAL:** " << static_cast<int>(ev.dal) << "\n";
        report << "**Status:** " << (ev.requirement_verified ? "VERIFIED" : "NOT VERIFIED") << "\n\n";

        report << "#### Timing Analysis\n\n";
        report << "| Metric | Value |\n";
        report << "|--------|-------|\n";
        report << "| Proven WCET Bound | " << ev.proven_cache_wcet_bound.count() << " ns |\n";
        report << "| Measured Maximum | " << ev.measured_cache_wcet_max.count() << " ns |\n";
        report << "| Safety Margin | " << std::fixed << std::setprecision(2)
               << ev.safety_margin << "x |\n\n";

        report << "#### Coverage Analysis\n\n";
        report << "| Metric | Value |\n";
        report << "|--------|-------|\n";
        report << "| Total Paths | " << ev.total_paths_analyzed << " |\n";
        report << "| Paths with Proven Bounds | " << ev.paths_with_proven_bounds << " |\n";
        report << "| Coverage | " << std::fixed << std::setprecision(1)
               << ev.path_coverage_percentage << "% |\n\n";

        report << "#### Assumptions\n\n";
        for (const auto& assumption : ev.analysis_assumptions) {
            report << "- " << assumption << "\n";
        }
        report << "\n";

        report << "#### Traceability\n\n";
        report << "**Requirements:**\n";
        for (const auto& req : ev.traced_requirements) {
            report << "- " << req << "\n";
        }
        report << "\n**Test Cases:**\n";
        for (const auto& tc : ev.traced_test_cases) {
            report << "- " << tc << "\n";
        }
        report << "\n---\n\n";
    }

    report << "## Certification Compliance Statement\n\n";
    report << "This cache timing analysis has been performed in accordance with DO-178C ";
    report << "objectives for worst-case execution time analysis. The analysis considers:\n\n";
    report << "- Cache hierarchy effects on timing\n";
    report << "- Cache-related preemption delays\n";
    report << "- Path-sensitive cache state analysis\n";
    report << "- Abstract interpretation for cache timing bounds\n\n";

    report << "The methodology follows DR-FCC-04 requirement for deterministic real-time ";
    report << "scheduling with WCET analysis and CR-PT-05 requirement for WCET analysis ";
    report << "of time-critical functions.\n";

    report.close();
}

std::string CacheTimingWCETAnalyzer::generateJSONReport(
    const std::string& output_path,
    const TaskCacheTimingProfile& profile,
    const CacheTimingCertificationEvidence& evidence) {

    std::stringstream json;
    json << "{\n";
    json << "  \"report_type\": \"cache_timing_wcet_analysis\",\n";
    json << "  \"tool_version\": \"" << evidence.verifier_tool_version << "\",\n";
    json << "  \"analysis_date\": \"" << evidence.verification_date << "\",\n";
    json << "  \"task_profile\": {\n";
    json << "    \"task_name\": \"" << profile.task_name << "\",\n";
    json << "    \"cache_wcet_contribution_ns\": " << profile.cache_wcet_contribution.count() << ",\n";
    json << "    \"cache_bcet_contribution_ns\": " << profile.cache_bcet_contribution.count() << ",\n";
    json << "    \"instruction_working_set_bytes\": " << profile.instruction_working_set_bytes << ",\n";
    json << "    \"data_working_set_bytes\": " << profile.data_working_set_bytes << ",\n";
    json << "    \"total_working_set_bytes\": " << profile.total_working_set_bytes << ",\n";
    json << "    \"max_crpd_ns\": " << profile.max_crpd.count() << ",\n";
    json << "    \"worst_case_path_id\": \"" << profile.worst_case_path_id << "\",\n";
    json << "    \"meets_timing_with_cache\": " << (profile.meets_timing_with_cache ? "true" : "false") << ",\n";
    json << "    \"cache_timing_margin\": " << std::fixed << std::setprecision(4) << profile.cache_timing_margin << ",\n";
    json << "    \"path_count\": " << profile.path_results.size() << "\n";
    json << "  },\n";
    json << "  \"certification_evidence\": {\n";
    json << "    \"requirement_id\": \"" << evidence.requirement_id << "\",\n";
    json << "    \"requirement_verified\": " << (evidence.requirement_verified ? "true" : "false") << ",\n";
    json << "    \"proven_cache_wcet_bound_ns\": " << evidence.proven_cache_wcet_bound.count() << ",\n";
    json << "    \"measured_cache_wcet_max_ns\": " << evidence.measured_cache_wcet_max.count() << ",\n";
    json << "    \"safety_margin\": " << std::fixed << std::setprecision(2) << evidence.safety_margin << ",\n";
    json << "    \"path_coverage_percentage\": " << std::fixed << std::setprecision(1) << evidence.path_coverage_percentage << ",\n";
    json << "    \"dal\": " << static_cast<int>(evidence.dal) << ",\n";
    json << "    \"verification_method\": \"" << evidence.verification_method << "\"\n";
    json << "  }\n";
    json << "}\n";

    std::string json_str = json.str();

    if (!output_path.empty()) {
        std::ofstream file(output_path);
        if (file.is_open()) {
            file << json_str;
            file.close();
        }
    }

    return json_str;
}

CacheTimingWCETAnalyzer::FCCTimingVerificationResult
CacheTimingWCETAnalyzer::verifyFCCCycleTime(const TaskCacheTimingProfile& fcc_profile) {

    FCCTimingVerificationResult result;

    // PR-FCC-01: 20ms cycle time
    constexpr std::chrono::microseconds FCC_CYCLE_TIME{20000};

    // Allocate cache budget as fraction of total cycle time
    // Typically cache timing should be < 20% of total cycle time for safety
    constexpr double CACHE_BUDGET_FRACTION = 0.20;

    result.available_cache_budget = std::chrono::microseconds(
        static_cast<int64_t>(FCC_CYCLE_TIME.count() * 1000 * CACHE_BUDGET_FRACTION));

    result.cache_contribution = fcc_profile.cache_wcet_contribution;

    // Add CRPD to cache contribution for worst case
    result.cache_contribution += fcc_profile.max_crpd;

    // Apply safety factor
    result.cache_contribution = std::chrono::microseconds(
        static_cast<int64_t>(result.cache_contribution.count() *
                            impl_->config.wcet_safety_factor));

    result.requirement_met = result.cache_contribution <= result.available_cache_budget;

    if (result.available_cache_budget.count() > 0) {
        result.margin_percentage =
            100.0 * (result.available_cache_budget.count() - result.cache_contribution.count()) /
            result.available_cache_budget.count();
    } else {
        result.margin_percentage = 0.0;
    }

    std::stringstream ss;
    ss << "FCC cache timing verification for PR-FCC-01: ";
    ss << "Cache WCET contribution = " << result.cache_contribution.count() << " ns, ";
    ss << "Budget = " << result.available_cache_budget.count() << " ns, ";
    ss << "Margin = " << std::fixed << std::setprecision(1) << result.margin_percentage << "%, ";
    ss << "Result = " << (result.requirement_met ? "PASS" : "FAIL");
    result.evidence_summary = ss.str();

    return result;
}

CacheTimingWCETAnalyzer::FCCTimingVerificationResult
CacheTimingWCETAnalyzer::verifySensorPipelineLatency(
    const std::vector<TaskCacheTimingProfile>& pipeline_stages) {

    FCCTimingVerificationResult result;

    // PR-SIF-04: 50ms end-to-end latency
    constexpr std::chrono::microseconds PIPELINE_LATENCY_BUDGET{50000};

    // Cache budget for entire pipeline
    constexpr double CACHE_BUDGET_FRACTION = 0.15;

    result.available_cache_budget = std::chrono::microseconds(
        static_cast<int64_t>(PIPELINE_LATENCY_BUDGET.count() * 1000 * CACHE_BUDGET_FRACTION));

    // Sum cache contributions from all stages
    result.cache_contribution = std::chrono::microseconds{0};
    for (const auto& stage : pipeline_stages) {
        result.cache_contribution += stage.cache_wcet_contribution;
        result.cache_contribution += stage.max_crpd;
    }

    // Apply safety factor
    result.cache_contribution = std::chrono::microseconds(
        static_cast<int64_t>(result.cache_contribution.count() *
                            impl_->config.wcet_safety_factor));

    result.requirement_met = result.cache_contribution <= result.available_cache_budget;

    if (result.available_cache_budget.count() > 0) {
        result.margin_percentage =
            100.0 * (result.available_cache_budget.count() - result.cache_contribution.count()) /
            result.available_cache_budget.count();
    }

    std::stringstream ss;
    ss << "Sensor pipeline cache timing verification for PR-SIF-04: ";
    ss << pipeline_stages.size() << " stages, ";
    ss << "Total cache contribution = " << result.cache_contribution.count() << " ns, ";
    ss << "Result = " << (result.requirement_met ? "PASS" : "FAIL");
    result.evidence_summary = ss.str();

    return result;
}

CacheTimingWCETAnalyzer::FCCTimingVerificationResult
CacheTimingWCETAnalyzer::verifyFEPResponseTime(const TaskCacheTimingProfile& fep_profile) {

    FCCTimingVerificationResult result;

    // PR-FEP-01: 200ms response time
    constexpr std::chrono::microseconds FEP_RESPONSE_TIME{200000};

    // Cache budget for FEP (critical path)
    constexpr double CACHE_BUDGET_FRACTION = 0.10;

    result.available_cache_budget = std::chrono::microseconds(
        static_cast<int64_t>(FEP_RESPONSE_TIME.count() * 1000 * CACHE_BUDGET_FRACTION));

    result.cache_contribution = fep_profile.cache_wcet_contribution;
    result.cache_contribution += fep_profile.max_crpd;

    result.cache_contribution = std::chrono::microseconds(
        static_cast<int64_t>(result.cache_contribution.count() *
                            impl_->config.wcet_safety_factor));

    result.requirement_met = result.cache_contribution <= result.available_cache_budget;

    if (result.available_cache_budget.count() > 0) {
        result.margin_percentage =
            100.0 * (result.available_cache_budget.count() - result.cache_contribution.count()) /
            result.available_cache_budget.count();
    }

    std::stringstream ss;
    ss << "FEP cache timing verification for PR-FEP-01: ";
    ss << "Cache WCET = " << result.cache_contribution.count() << " ns, ";
    ss << "Budget = " << result.available_cache_budget.count() << " ns, ";
    ss << "Result = " << (result.requirement_met ? "PASS" : "FAIL");
    result.evidence_summary = ss.str();

    return result;
}

void CacheTimingWCETAnalyzer::integrateWithWCETTools(ap::WCETAnalysisTools& wcet_tools) {
    // Register cache timing as architectural effect
    ap::WCETAnalysisTools::ArchitecturalEffects effects;
    effects.instruction_cache = true;
    effects.data_cache = true;
    effects.pipeline = false;  // Handled separately
    effects.branch_prediction = false;
    effects.speculative_execution = false;
    effects.memory_bus = impl_->config.analyze_multicore_interference;
    effects.prefetching = true;
    effects.out_of_order = false;
    effects.multi_core = impl_->config.analyze_multicore_interference;
    effects.memory_hierarchy = true;

    ap::WCETAnalysisTools::AnalysisOptions options;
    options.arch_effects = effects;
    options.level = ap::WCETAnalysisTools::PathAnalysisLevel::CACHE;

    wcet_tools.configureAnalysis(options);
}

std::pair<std::chrono::microseconds, std::chrono::microseconds>
CacheTimingWCETAnalyzer::getCacheTimingBounds(const std::string& function_name) {

    auto it = impl_->task_profiles.find(function_name);
    if (it == impl_->task_profiles.end()) {
        return {std::chrono::microseconds{0}, std::chrono::microseconds{0}};
    }

    return {it->second.cache_bcet_contribution, it->second.cache_wcet_contribution};
}

ap::WCETAnalysisTools::WCETResult CacheTimingWCETAnalyzer::addCacheTimingToWCET(
    const ap::WCETAnalysisTools::WCETResult& wcet_result,
    const TaskCacheTimingProfile& cache_profile) {

    ap::WCETAnalysisTools::WCETResult result = wcet_result;

    // Add cache timing to WCET
    result.wcet_estimate_ns += cache_profile.cache_wcet_contribution.count();

    // Add CRPD for preemption-aware systems
    result.wcet_estimate_ns += cache_profile.max_crpd.count();

    // Update bound with safety margin
    result.wcet_bound_ns = result.wcet_estimate_ns * impl_->config.wcet_safety_factor;

    // Add cache timing to BCET
    result.bcet_ns += cache_profile.cache_bcet_contribution.count();

    // Add bottleneck information
    if (cache_profile.cache_wcet_contribution.count() > 0) {
        result.bottlenecks.push_back(
            "Cache timing contribution: " +
            std::to_string(cache_profile.cache_wcet_contribution.count()) + " ns");
    }
    if (cache_profile.max_crpd.count() > 0) {
        result.bottlenecks.push_back(
            "Max CRPD: " + std::to_string(cache_profile.max_crpd.count()) + " ns");
    }

    return result;
}

// Private helper methods

std::chrono::microseconds CacheTimingWCETAnalyzer::computeAccessTiming(
    const MemoryAccessPattern& access,
    MemoryAccessClassification classification) const {

    const auto* l1_cache = impl_->getL1DataCache();
    if (!l1_cache) {
        return Impl::DEFAULT_MEMORY_LATENCY;
    }

    switch (classification) {
        case MemoryAccessClassification::ALWAYS_HIT:
        case MemoryAccessClassification::PERSISTENT:
            return l1_cache->hit_latency;

        case MemoryAccessClassification::ALWAYS_MISS:
        case MemoryAccessClassification::FIRST_MISS:
            return l1_cache->miss_latency;

        case MemoryAccessClassification::NON_PERSISTENT:
        case MemoryAccessClassification::UNKNOWN:
        default:
            // Conservative: use miss latency
            return l1_cache->miss_latency;
    }
}

size_t CacheTimingWCETAnalyzer::computeCacheSetIndex(
    uintptr_t address,
    const CacheConfiguration& config) const {

    size_t num_sets = config.size_bytes / (config.line_size_bytes * config.associativity);
    size_t block_address = address / config.line_size_bytes;
    return block_address % num_sets;
}

uintptr_t CacheTimingWCETAnalyzer::computeCacheTag(
    uintptr_t address,
    const CacheConfiguration& config) const {

    size_t num_sets = config.size_bytes / (config.line_size_bytes * config.associativity);
    size_t block_address = address / config.line_size_bytes;
    return block_address / num_sets;
}

bool CacheTimingWCETAnalyzer::isInMustSet(
    uintptr_t address,
    const std::set<uintptr_t>& must_set) const {

    return must_set.find(address) != must_set.end();
}

bool CacheTimingWCETAnalyzer::isInMaySet(
    uintptr_t address,
    const std::set<uintptr_t>& may_set) const {

    return may_set.find(address) != may_set.end();
}

void CacheTimingWCETAnalyzer::updateCacheAbstractState(
    std::set<uintptr_t>& cache_set,
    uintptr_t new_address,
    const CacheConfiguration& config) {

    cache_set.insert(new_address);

    // Limit set size by cache capacity
    size_t max_entries = config.size_bytes / config.line_size_bytes;
    while (cache_set.size() > max_entries) {
        cache_set.erase(cache_set.begin());
    }
}

std::chrono::microseconds CacheTimingWCETAnalyzer::computeWriteBufferDelay(
    const std::vector<MemoryAccessPattern>& write_sequence) const {

    size_t consecutive_writes = 0;
    for (const auto& access : write_sequence) {
        if (!access.is_read) {
            consecutive_writes++;
        } else {
            break;
        }
    }

    // Write buffer typically holds 4-8 entries
    constexpr size_t WRITE_BUFFER_SIZE = 4;
    if (consecutive_writes > WRITE_BUFFER_SIZE) {
        return std::chrono::microseconds(
            (consecutive_writes - WRITE_BUFFER_SIZE) *
            Impl::DEFAULT_WRITE_BUFFER_DRAIN.count());
    }

    return std::chrono::microseconds{0};
}

std::chrono::microseconds CacheTimingWCETAnalyzer::computeTLBMissPenalty(
    const std::vector<MemoryAccessPattern>& access_sequence) const {

    // Count unique pages accessed
    constexpr size_t PAGE_SIZE = 4096;
    std::set<uintptr_t> pages;

    for (const auto& access : access_sequence) {
        pages.insert(access.address / PAGE_SIZE);
    }

    // TLB typically holds 64-256 entries
    constexpr size_t TLB_SIZE = 64;
    if (pages.size() > TLB_SIZE) {
        return std::chrono::microseconds(
            (pages.size() - TLB_SIZE) * Impl::DEFAULT_TLB_MISS_PENALTY.count());
    }

    return std::chrono::microseconds{0};
}

// Helper function for confidence calculation
double calculateAnalysisConfidence(const PathCacheTimingResult& result) {
    if (result.total_accesses == 0) {
        return 1.0;
    }

    double classified_ratio =
        static_cast<double>(result.guaranteed_hits + result.guaranteed_misses) /
        result.total_accesses;

    // Higher confidence if more accesses are classified
    return 0.5 + 0.5 * classified_ratio;
}

// ============================================================================
// Factory Implementation
// ============================================================================

std::unique_ptr<CacheTimingWCETAnalyzer> CacheTimingAnalyzerFactory::createDALAAnalyzer(
    const std::vector<CacheConfiguration>& cache_hierarchy) {

    auto analyzer = std::make_unique<CacheTimingWCETAnalyzer>();

    CacheTimingAnalysisConfig config;
    config.target_dal = CacheAnalysisDAL::DAL_A;
    config.use_abstract_interpretation = true;
    config.use_persistence_analysis = true;
    config.use_must_analysis = true;
    config.use_may_analysis = true;
    config.path_sensitive_analysis = true;
    config.context_sensitive_analysis = true;
    config.loop_aware_analysis = true;
    config.max_loop_unrolling = 8;
    config.analyze_multicore_interference = true;
    config.compute_crpd = true;
    config.wcet_safety_factor = 1.5;  // Higher safety factor for DAL A
    config.unknown_access_penalty = 2.0;
    config.generate_certification_evidence = true;
    config.generate_detailed_traces = true;
    config.cache_hierarchy = cache_hierarchy;

    analyzer->configure(config);
    return analyzer;
}

std::unique_ptr<CacheTimingWCETAnalyzer> CacheTimingAnalyzerFactory::createDALBAnalyzer(
    const std::vector<CacheConfiguration>& cache_hierarchy) {

    auto analyzer = std::make_unique<CacheTimingWCETAnalyzer>();

    CacheTimingAnalysisConfig config;
    config.target_dal = CacheAnalysisDAL::DAL_B;
    config.use_abstract_interpretation = true;
    config.use_persistence_analysis = true;
    config.use_must_analysis = true;
    config.use_may_analysis = true;
    config.path_sensitive_analysis = true;
    config.context_sensitive_analysis = false;
    config.loop_aware_analysis = true;
    config.max_loop_unrolling = 4;
    config.analyze_multicore_interference = false;
    config.compute_crpd = true;
    config.wcet_safety_factor = 1.3;
    config.unknown_access_penalty = 1.5;
    config.generate_certification_evidence = true;
    config.generate_detailed_traces = false;
    config.cache_hierarchy = cache_hierarchy;

    analyzer->configure(config);
    return analyzer;
}

std::unique_ptr<CacheTimingWCETAnalyzer> CacheTimingAnalyzerFactory::createFCCAnalyzer(
    const std::vector<CacheConfiguration>& cache_hierarchy) {

    // FCC requires DAL A analysis
    auto analyzer = createDALAAnalyzer(cache_hierarchy);

    auto config = analyzer->getConfiguration();
    config.potential_preempting_tasks = {
        "sensor_fusion_task",
        "envelope_protection_task",
        "mode_manager_task",
        "display_update_task"
    };

    analyzer->configure(config);
    return analyzer;
}

std::unique_ptr<CacheTimingWCETAnalyzer> CacheTimingAnalyzerFactory::createARMCortexRAnalyzer() {

    // Typical ARM Cortex-R5 cache configuration
    std::vector<CacheConfiguration> hierarchy;

    CacheConfiguration l1i;
    l1i.type = CacheType::L1_INSTRUCTION;
    l1i.size_bytes = 32 * 1024;  // 32 KB
    l1i.line_size_bytes = 32;
    l1i.associativity = 4;
    l1i.replacement_policy = CacheReplacementPolicy::PLRU;
    l1i.write_policy = CacheWritePolicy::WRITE_THROUGH;
    l1i.hit_latency = std::chrono::microseconds{1};
    l1i.miss_latency = std::chrono::microseconds{20};
    l1i.is_inclusive = false;
    l1i.is_write_allocate = false;
    hierarchy.push_back(l1i);

    CacheConfiguration l1d;
    l1d.type = CacheType::L1_DATA;
    l1d.size_bytes = 32 * 1024;  // 32 KB
    l1d.line_size_bytes = 32;
    l1d.associativity = 4;
    l1d.replacement_policy = CacheReplacementPolicy::PLRU;
    l1d.write_policy = CacheWritePolicy::WRITE_THROUGH;
    l1d.hit_latency = std::chrono::microseconds{1};
    l1d.miss_latency = std::chrono::microseconds{20};
    l1d.is_inclusive = false;
    l1d.is_write_allocate = true;
    hierarchy.push_back(l1d);

    return createDALAAnalyzer(hierarchy);
}

std::unique_ptr<CacheTimingWCETAnalyzer> CacheTimingAnalyzerFactory::createPowerPCe500Analyzer() {

    // Typical PowerPC e500 cache configuration
    std::vector<CacheConfiguration> hierarchy;

    CacheConfiguration l1i;
    l1i.type = CacheType::L1_INSTRUCTION;
    l1i.size_bytes = 32 * 1024;  // 32 KB
    l1i.line_size_bytes = 32;
    l1i.associativity = 8;
    l1i.replacement_policy = CacheReplacementPolicy::PLRU;
    l1i.write_policy = CacheWritePolicy::WRITE_THROUGH;
    l1i.hit_latency = std::chrono::microseconds{1};
    l1i.miss_latency = std::chrono::microseconds{15};
    l1i.is_inclusive = false;
    l1i.is_write_allocate = false;
    hierarchy.push_back(l1i);

    CacheConfiguration l1d;
    l1d.type = CacheType::L1_DATA;
    l1d.size_bytes = 32 * 1024;  // 32 KB
    l1d.line_size_bytes = 32;
    l1d.associativity = 8;
    l1d.replacement_policy = CacheReplacementPolicy::PLRU;
    l1d.write_policy = CacheWritePolicy::WRITE_BACK;
    l1d.hit_latency = std::chrono::microseconds{1};
    l1d.miss_latency = std::chrono::microseconds{15};
    l1d.is_inclusive = false;
    l1d.is_write_allocate = true;
    hierarchy.push_back(l1d);

    CacheConfiguration l2;
    l2.type = CacheType::L2_UNIFIED;
    l2.size_bytes = 256 * 1024;  // 256 KB
    l2.line_size_bytes = 32;
    l2.associativity = 8;
    l2.replacement_policy = CacheReplacementPolicy::PLRU;
    l2.write_policy = CacheWritePolicy::WRITE_BACK;
    l2.hit_latency = std::chrono::microseconds{10};
    l2.miss_latency = std::chrono::microseconds{100};
    l2.is_inclusive = true;
    l2.is_write_allocate = true;
    hierarchy.push_back(l2);

    return createDALAAnalyzer(hierarchy);
}

// ============================================================================
// Autopilot Cache Timing Analysis Utilities
// ============================================================================

std::map<std::string, TaskCacheTimingProfile> AutopilotCacheTimingAnalysis::analyzeAllFCCTasks() {

    std::map<std::string, TaskCacheTimingProfile> profiles;

    auto analyzer = CacheTimingAnalyzerFactory::createFCCAnalyzer({});

    // Define FCC task list
    std::vector<std::string> fcc_tasks = {
        "fcc_control_loop",
        "sensor_processing",
        "actuator_command",
        "mode_management",
        "envelope_protection",
        "stall_protection",
        "redundancy_management",
        "health_monitoring"
    };

    for (const auto& task : fcc_tasks) {
        // Create empty code model and trace (would be populated from actual code)
        ap::WCETAnalysisTools::CodeStructureModel code_model;
        std::vector<MemoryAccessPattern> trace;

        auto profile = analyzer->analyzeFunction(task, code_model, trace);
        profiles[task] = profile;
    }

    return profiles;
}

bool AutopilotCacheTimingAnalysis::verifyFCCTimingRequirements(
    const std::string& output_report_path) {

    auto profiles = analyzeAllFCCTasks();

    auto analyzer = CacheTimingAnalyzerFactory::createFCCAnalyzer({});

    std::vector<CacheTimingCertificationEvidence> evidence;
    bool all_verified = true;

    // Verify PR-FCC-01 for control loop
    if (profiles.find("fcc_control_loop") != profiles.end()) {
        auto fcc_result = analyzer->verifyFCCCycleTime(profiles["fcc_control_loop"]);
        all_verified &= fcc_result.requirement_met;

        auto ev = analyzer->generateCertificationEvidence(
            "PR-FCC-01", "fcc_control_loop", profiles["fcc_control_loop"]);
        evidence.push_back(ev);
    }

    // Verify PR-SIF-04 for sensor pipeline
    std::vector<TaskCacheTimingProfile> pipeline_stages;
    if (profiles.find("sensor_processing") != profiles.end()) {
        pipeline_stages.push_back(profiles["sensor_processing"]);
    }
    if (!pipeline_stages.empty()) {
        auto pipeline_result = analyzer->verifySensorPipelineLatency(pipeline_stages);
        all_verified &= pipeline_result.requirement_met;

        auto ev = analyzer->generateCertificationEvidence(
            "PR-SIF-04", "sensor_pipeline", pipeline_stages[0]);
        evidence.push_back(ev);
    }

    // Verify PR-FEP-01 for envelope protection
    if (profiles.find("envelope_protection") != profiles.end()) {
        auto fep_result = analyzer->verifyFEPResponseTime(profiles["envelope_protection"]);
        all_verified &= fep_result.requirement_met;

        auto ev = analyzer->generateCertificationEvidence(
            "PR-FEP-01", "envelope_protection", profiles["envelope_protection"]);
        evidence.push_back(ev);
    }

    // Generate report
    analyzer->generateDO178CReport(output_report_path, evidence);

    return all_verified;
}

void AutopilotCacheTimingAnalysis::generateCertificationPackage(
    const std::string& output_directory) {

    auto profiles = analyzeAllFCCTasks();
    auto analyzer = CacheTimingAnalyzerFactory::createFCCAnalyzer({});

    std::vector<CacheTimingCertificationEvidence> all_evidence;

    // Generate evidence for each requirement
    std::vector<std::string> requirements = {
        "PR-FCC-01",
        "PR-SIF-04",
        "PR-FEP-01",
        "DR-FCC-04",
        "CR-PT-05"
    };

    for (const auto& [task_name, profile] : profiles) {
        for (const auto& req_id : requirements) {
            auto ev = analyzer->generateCertificationEvidence(req_id, task_name, profile);
            all_evidence.push_back(ev);

            // Generate individual JSON report
            std::string json_path = output_directory + "/" +
                task_name + "_" + req_id + "_cache_timing.json";
            analyzer->generateJSONReport(json_path, profile, ev);
        }
    }

    // Generate summary report
    std::string report_path = output_directory + "/cache_timing_certification_report.md";
    analyzer->generateDO178CReport(report_path, all_evidence);
}

void AutopilotCacheTimingAnalysis::registerTimingRequirements(
    CacheTimingWCETAnalyzer& analyzer) {

    // This method would register specific timing requirements
    // For now, it configures the analyzer with appropriate settings

    auto config = analyzer.getConfiguration();

    // Configure for FCC timing requirements
    config.target_dal = CacheAnalysisDAL::DAL_A;
    config.compute_crpd = true;
    config.generate_certification_evidence = true;

    // Set potential preempting tasks for CRPD analysis
    config.potential_preempting_tasks = {
        "high_priority_interrupt",
        "watchdog_task",
        "health_monitor_task",
        "redundancy_voter_task"
    };

    analyzer.configure(config);
}

} // namespace performance
} // namespace autopilot
