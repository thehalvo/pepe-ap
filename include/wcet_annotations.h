#pragma once

#include "wcet_analysis_tools.h"
#include <string>
#include <chrono>
#include <atomic>
#include <memory>
#include <functional>
#include <map>
#include <vector>
#include <mutex>
#include <thread>

namespace ap {

/**
 * @brief Thread local function call stack for tracking current function context
 *
 * Uses platform specific intrinsics where available for production function name detection
 * per CR-PT-05 requirements for WCET analysis of time critical functions.
 */
class WCETFunctionContext {
public:
    static WCETFunctionContext& getInstance() {
        static thread_local WCETFunctionContext instance;
        return instance;
    }

    void pushFunction(const std::string& function_name) {
        std::lock_guard<std::mutex> lock(mutex_);
        function_stack_.push_back(function_name);
    }

    void popFunction() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!function_stack_.empty()) {
            function_stack_.pop_back();
        }
    }

    std::string getCurrentFunction() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (function_stack_.empty()) {
            return "global";
        }
        return function_stack_.back();
    }

    std::vector<std::string> getCallStack() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return function_stack_;
    }

private:
    WCETFunctionContext() = default;
    mutable std::mutex mutex_;
    std::vector<std::string> function_stack_;
};

/**
 * @brief RAII function scope tracker for automatic function context management
 */
class WCETFunctionScope {
public:
    explicit WCETFunctionScope(const char* function_name)
        : function_name_(function_name) {
        WCETFunctionContext::getInstance().pushFunction(function_name_);
    }

    ~WCETFunctionScope() {
        WCETFunctionContext::getInstance().popFunction();
    }

    WCETFunctionScope(const WCETFunctionScope&) = delete;
    WCETFunctionScope& operator=(const WCETFunctionScope&) = delete;

private:
    std::string function_name_;
};

/**
 * @brief Centralized measurement data storage for WCET analysis
 */
class WCETMeasurementStore {
public:
    struct BlockTiming {
        std::string block_id;
        std::chrono::nanoseconds total_time{0};
        size_t execution_count = 0;
        std::chrono::nanoseconds min_time{std::chrono::nanoseconds::max()};
        std::chrono::nanoseconds max_time{0};
    };

    struct LoopMeasurement {
        std::string loop_id;
        size_t max_iterations = 0;
        size_t total_iterations = 0;
        size_t execution_count = 0;
        std::chrono::nanoseconds total_time{0};
    };

    struct BranchStatistics {
        std::string branch_id;
        size_t taken_count = 0;
        size_t not_taken_count = 0;
    };

    struct MemoryAccessRecord {
        size_t address;
        bool is_read;
        size_t size;
        std::chrono::high_resolution_clock::time_point timestamp;
    };

    struct CacheEvent {
        size_t address;
        bool hit;
        std::chrono::high_resolution_clock::time_point timestamp;
    };

    static WCETMeasurementStore& getInstance() {
        static WCETMeasurementStore instance;
        return instance;
    }

    void recordBlockTiming(const std::string& block_id, std::chrono::nanoseconds duration) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto& timing = block_timings_[block_id];
        timing.block_id = block_id;
        timing.total_time += duration;
        timing.execution_count++;
        if (duration < timing.min_time) timing.min_time = duration;
        if (duration > timing.max_time) timing.max_time = duration;
    }

    void recordLoopIteration(const std::string& loop_id, size_t iterations) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto& measurement = loop_measurements_[loop_id];
        measurement.loop_id = loop_id;
        measurement.total_iterations += iterations;
        measurement.execution_count++;
        if (iterations > measurement.max_iterations) {
            measurement.max_iterations = iterations;
        }
    }

    void recordLoopTiming(const std::string& loop_id, std::chrono::nanoseconds duration) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto& measurement = loop_measurements_[loop_id];
        measurement.loop_id = loop_id;
        measurement.total_time += duration;
    }

    void recordBranchDecision(const std::string& branch_id, bool taken) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto& stats = branch_statistics_[branch_id];
        stats.branch_id = branch_id;
        if (taken) {
            stats.taken_count++;
        } else {
            stats.not_taken_count++;
        }
    }

    void recordMemoryAccess(size_t address, bool is_read, size_t size) {
        std::lock_guard<std::mutex> lock(mutex_);
        MemoryAccessRecord record;
        record.address = address;
        record.is_read = is_read;
        record.size = size;
        record.timestamp = std::chrono::high_resolution_clock::now();
        memory_accesses_.push_back(record);

        if (is_read) {
            memory_read_count_++;
            memory_bytes_read_ += size;
        } else {
            memory_write_count_++;
            memory_bytes_written_ += size;
        }
    }

    void recordCacheEvent(bool hit, size_t address) {
        std::lock_guard<std::mutex> lock(mutex_);
        CacheEvent event;
        event.address = address;
        event.hit = hit;
        event.timestamp = std::chrono::high_resolution_clock::now();
        cache_events_.push_back(event);

        if (hit) {
            cache_hit_count_++;
        } else {
            cache_miss_count_++;
        }
    }

    BlockTiming getBlockTiming(const std::string& block_id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = block_timings_.find(block_id);
        if (it != block_timings_.end()) {
            return it->second;
        }
        return BlockTiming{block_id};
    }

    LoopMeasurement getLoopMeasurement(const std::string& loop_id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = loop_measurements_.find(loop_id);
        if (it != loop_measurements_.end()) {
            return it->second;
        }
        return LoopMeasurement{loop_id};
    }

    BranchStatistics getBranchStatistics(const std::string& branch_id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = branch_statistics_.find(branch_id);
        if (it != branch_statistics_.end()) {
            return it->second;
        }
        return BranchStatistics{branch_id};
    }

    size_t getCacheHitCount() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return cache_hit_count_;
    }

    size_t getCacheMissCount() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return cache_miss_count_;
    }

    double getCacheHitRate() const {
        std::lock_guard<std::mutex> lock(mutex_);
        size_t total = cache_hit_count_ + cache_miss_count_;
        if (total == 0) return 0.0;
        return static_cast<double>(cache_hit_count_) / static_cast<double>(total);
    }

    size_t getMemoryReadCount() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return memory_read_count_;
    }

    size_t getMemoryWriteCount() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return memory_write_count_;
    }

    std::map<std::string, BlockTiming> getAllBlockTimings() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return block_timings_;
    }

    std::map<std::string, LoopMeasurement> getAllLoopMeasurements() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return loop_measurements_;
    }

    std::map<std::string, BranchStatistics> getAllBranchStatistics() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return branch_statistics_;
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        block_timings_.clear();
        loop_measurements_.clear();
        branch_statistics_.clear();
        memory_accesses_.clear();
        cache_events_.clear();
        cache_hit_count_ = 0;
        cache_miss_count_ = 0;
        memory_read_count_ = 0;
        memory_write_count_ = 0;
        memory_bytes_read_ = 0;
        memory_bytes_written_ = 0;
    }

private:
    WCETMeasurementStore() = default;
    mutable std::mutex mutex_;
    std::map<std::string, BlockTiming> block_timings_;
    std::map<std::string, LoopMeasurement> loop_measurements_;
    std::map<std::string, BranchStatistics> branch_statistics_;
    std::vector<MemoryAccessRecord> memory_accesses_;
    std::vector<CacheEvent> cache_events_;
    size_t cache_hit_count_ = 0;
    size_t cache_miss_count_ = 0;
    size_t memory_read_count_ = 0;
    size_t memory_write_count_ = 0;
    size_t memory_bytes_read_ = 0;
    size_t memory_bytes_written_ = 0;
};

/**
 * @brief WCET Annotation Macros
 *
 * These macros allow developers to annotate code with WCET relevant information
 * for static analysis and accurate WCET bounds computation per CR-PT-05.
 */

#define WCET_LOOP_BOUND(loop_id, max_iterations) \
    static_assert((max_iterations) > 0, "Loop bound must be positive"); \
    ap::WCETAnnotationHelper::annotateLoopBound(loop_id, max_iterations)

#define WCET_INFEASIBLE_PATH(path_id, condition) \
    ap::WCETAnnotationHelper::annotateInfeasiblePath(path_id, #condition)

#define WCET_MEMORY_PATTERN(pattern_id, access_type) \
    ap::WCETAnnotationHelper::annotateMemoryPattern(pattern_id, access_type)

#define WCET_EXECUTION_FREQ(block_id, frequency) \
    ap::WCETAnnotationHelper::annotateExecutionFrequency(block_id, frequency)

#define WCET_BRANCH_PROB(branch_id, true_prob) \
    ap::WCETAnnotationHelper::annotateBranchProbability(branch_id, true_prob)

#define WCET_MEASURE_FUNCTION(function_name) \
    ap::WCETFunctionScope _wcet_scope_##__LINE__(#function_name); \
    auto _wcet_profiler_##function_name = ap::WCETMeasurement::startFunction(#function_name)

#define WCET_END_FUNCTION(function_name) \
    ap::WCETMeasurement::endFunction(_wcet_profiler_##function_name)

#define WCET_BLOCK_START(block_id) \
    auto _wcet_block_##block_id = ap::WCETMeasurement::startBlock(#block_id)

#define WCET_BLOCK_END(block_id) \
    ap::WCETMeasurement::endBlock(_wcet_block_##block_id)

#define WCET_RECORD_BRANCH(branch_id, taken) \
    ap::WCETMeasurement::recordBranch(#branch_id, taken)

#define WCET_LOOP_START(loop_id) \
    auto _wcet_loop_##loop_id = ap::WCETMeasurement::startLoop(#loop_id)

#define WCET_LOOP_END(loop_id) \
    ap::WCETMeasurement::endLoop(_wcet_loop_##loop_id)

#define WCET_LOOP_ITERATION(loop_id, iteration) \
    ap::WCETMeasurement::recordLoopIteration(#loop_id, iteration)

#define WCET_MEMORY_ACCESS(address, is_read, size) \
    ap::WCETMeasurement::recordMemoryAccess(address, is_read, size)

#define WCET_CACHE_EVENT(hit, address) \
    ap::WCETMeasurement::recordCacheEvent(hit, address)

/**
 * @brief Helper class for WCET annotations
 *
 * This class provides static methods to register annotations with the WCET analysis system.
 */
class WCETAnnotationHelper {
public:
    static void annotateLoopBound(const std::string& loop_id, int max_iterations) {
        WCETAnalysisTools::WCETAnnotation annotation;
        annotation.function_name = getCurrentFunction();
        annotation.location = loop_id;
        annotation.type = WCETAnalysisTools::WCETAnnotation::AnnotationType::LOOP_BOUND;
        annotation.constraint = std::to_string(max_iterations);
        annotation.rationale = "Developer specified loop bound";

        WCETAnalysisTools::getInstance().addAnnotation(annotation);
    }

    static void annotateInfeasiblePath(const std::string& path_id, const std::string& condition) {
        WCETAnalysisTools::WCETAnnotation annotation;
        annotation.function_name = getCurrentFunction();
        annotation.location = path_id;
        annotation.type = WCETAnalysisTools::WCETAnnotation::AnnotationType::INFEASIBLE_PATH;
        annotation.constraint = condition;
        annotation.rationale = "Developer specified infeasible path";

        WCETAnalysisTools::getInstance().addAnnotation(annotation);
    }

    static void annotateMemoryPattern(const std::string& pattern_id, const std::string& access_type) {
        WCETAnalysisTools::WCETAnnotation annotation;
        annotation.function_name = getCurrentFunction();
        annotation.location = pattern_id;
        annotation.type = WCETAnalysisTools::WCETAnnotation::AnnotationType::MEMORY_ACCESS_PATTERN;
        annotation.constraint = access_type;
        annotation.rationale = "Developer specified memory access pattern";

        WCETAnalysisTools::getInstance().addAnnotation(annotation);
    }

    static void annotateExecutionFrequency(const std::string& block_id, double frequency) {
        WCETAnalysisTools::WCETAnnotation annotation;
        annotation.function_name = getCurrentFunction();
        annotation.location = block_id;
        annotation.type = WCETAnalysisTools::WCETAnnotation::AnnotationType::EXECUTION_FREQUENCY;
        annotation.constraint = std::to_string(frequency);
        annotation.rationale = "Developer specified execution frequency";

        WCETAnalysisTools::getInstance().addAnnotation(annotation);
    }

    static void annotateBranchProbability(const std::string& branch_id, double true_prob) {
        WCETAnalysisTools::WCETAnnotation annotation;
        annotation.function_name = getCurrentFunction();
        annotation.location = branch_id;
        annotation.type = WCETAnalysisTools::WCETAnnotation::AnnotationType::FLOW_CONSTRAINT;
        annotation.constraint = std::to_string(true_prob);
        annotation.rationale = "Developer specified branch probability";

        WCETAnalysisTools::getInstance().addAnnotation(annotation);
    }

private:
    static std::string getCurrentFunction() {
        return WCETFunctionContext::getInstance().getCurrentFunction();
    }
};

/**
 * @brief WCET Measurement class
 *
 * This class provides methods to measure WCET during runtime per CR-PT-05.
 */
class WCETMeasurement {
public:
    struct FunctionHandle {
        std::string function_name;
        std::chrono::high_resolution_clock::time_point start_time;
        std::string execution_path;
    };

    struct BlockHandle {
        std::string block_id;
        std::chrono::high_resolution_clock::time_point start_time;
    };

    struct LoopHandle {
        std::string loop_id;
        size_t iterations;
        std::chrono::high_resolution_clock::time_point start_time;
    };

    static FunctionHandle startFunction(const std::string& function_name) {
        FunctionHandle handle;
        handle.function_name = function_name;
        handle.start_time = std::chrono::high_resolution_clock::now();
        handle.execution_path = function_name + "::entry";
        return handle;
    }

    static void endFunction(const FunctionHandle& handle) {
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            end_time - handle.start_time).count();

        WCETAnalysisTools::getInstance().recordExecutionTime(
            handle.function_name,
            static_cast<double>(duration_ns),
            handle.execution_path);
    }

    static BlockHandle startBlock(const std::string& block_id) {
        BlockHandle handle;
        handle.block_id = block_id;
        handle.start_time = std::chrono::high_resolution_clock::now();
        return handle;
    }

    static void endBlock(const BlockHandle& handle) {
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
            end_time - handle.start_time);

        WCETMeasurementStore::getInstance().recordBlockTiming(handle.block_id, duration);
    }

    static LoopHandle startLoop(const std::string& loop_id) {
        LoopHandle handle;
        handle.loop_id = loop_id;
        handle.iterations = 0;
        handle.start_time = std::chrono::high_resolution_clock::now();
        return handle;
    }

    static void endLoop(const LoopHandle& handle) {
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
            end_time - handle.start_time);

        WCETMeasurementStore::getInstance().recordLoopIteration(handle.loop_id, handle.iterations);
        WCETMeasurementStore::getInstance().recordLoopTiming(handle.loop_id, duration);
    }

    static void recordLoopIteration(const std::string& loop_id, size_t iteration) {
        WCETMeasurementStore::getInstance().recordLoopIteration(loop_id, iteration);
    }

    static void recordBranch(const std::string& branch_id, bool taken) {
        WCETMeasurementStore::getInstance().recordBranchDecision(branch_id, taken);
    }

    static void recordMemoryAccess(size_t address, bool is_read, size_t size) {
        WCETMeasurementStore::getInstance().recordMemoryAccess(address, is_read, size);
    }

    static void recordCacheEvent(bool hit, size_t address) {
        WCETMeasurementStore::getInstance().recordCacheEvent(hit, address);
    }
};

/**
 * @brief Instrumentation controller for WCET analysis
 *
 * Provides instrumentation insertion and control for runtime WCET measurement
 * per DR-FCC-04 deterministic scheduling and CR-PT-05 WCET analysis requirements.
 */
class WCETInstrumentation {
public:
    struct InstrumentationConfig {
        bool enable_function_timing = true;
        bool enable_block_timing = true;
        bool enable_loop_tracking = true;
        bool enable_branch_tracking = true;
        bool enable_memory_tracking = false;
        bool enable_cache_tracking = false;
        size_t sampling_rate = 1;
        bool use_hardware_counters = false;
    };

    static WCETInstrumentation& getInstance() {
        static WCETInstrumentation instance;
        return instance;
    }

    void configure(const InstrumentationConfig& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        config_ = config;
    }

    InstrumentationConfig getConfig() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return config_;
    }

    void instrumentFunction(const std::string& function_name) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!config_.enable_function_timing) return;

        instrumented_functions_.insert(function_name);

        WCETAnalysisTools::WCETAnnotation annotation;
        annotation.function_name = function_name;
        annotation.type = WCETAnalysisTools::WCETAnnotation::AnnotationType::EXECUTION_TIME;
        annotation.location = function_name;
        annotation.rationale = "Runtime instrumentation enabled";
        WCETAnalysisTools::getInstance().addAnnotation(annotation);
    }

    void instrumentLoop(const std::string& loop_id) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!config_.enable_loop_tracking) return;

        instrumented_loops_.insert(loop_id);
    }

    void instrumentBranch(const std::string& branch_id) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!config_.enable_branch_tracking) return;

        instrumented_branches_.insert(branch_id);
    }

    void instrumentMemoryAccess(const std::string& address_range) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!config_.enable_memory_tracking) return;

        instrumented_memory_regions_.insert(address_range);
    }

    void instrumentCacheAccess() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!config_.enable_cache_tracking) return;

        cache_instrumentation_enabled_ = true;
    }

    bool isFunctionInstrumented(const std::string& function_name) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return instrumented_functions_.count(function_name) > 0;
    }

    bool isLoopInstrumented(const std::string& loop_id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return instrumented_loops_.count(loop_id) > 0;
    }

    void enableAll() {
        std::lock_guard<std::mutex> lock(mutex_);
        config_.enable_function_timing = true;
        config_.enable_block_timing = true;
        config_.enable_loop_tracking = true;
        config_.enable_branch_tracking = true;
        config_.enable_memory_tracking = true;
        config_.enable_cache_tracking = true;
    }

    void disableAll() {
        std::lock_guard<std::mutex> lock(mutex_);
        config_.enable_function_timing = false;
        config_.enable_block_timing = false;
        config_.enable_loop_tracking = false;
        config_.enable_branch_tracking = false;
        config_.enable_memory_tracking = false;
        config_.enable_cache_tracking = false;
    }

    void reset() {
        std::lock_guard<std::mutex> lock(mutex_);
        instrumented_functions_.clear();
        instrumented_loops_.clear();
        instrumented_branches_.clear();
        instrumented_memory_regions_.clear();
        cache_instrumentation_enabled_ = false;
    }

    std::set<std::string> getInstrumentedFunctions() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return instrumented_functions_;
    }

private:
    WCETInstrumentation() = default;
    mutable std::mutex mutex_;
    InstrumentationConfig config_;
    std::set<std::string> instrumented_functions_;
    std::set<std::string> instrumented_loops_;
    std::set<std::string> instrumented_branches_;
    std::set<std::string> instrumented_memory_regions_;
    bool cache_instrumentation_enabled_ = false;
};

/**
 * @brief RAII block timing helper
 */
class WCETBlockTimer {
public:
    explicit WCETBlockTimer(const std::string& block_id)
        : block_id_(block_id)
        , start_time_(std::chrono::high_resolution_clock::now()) {}

    ~WCETBlockTimer() {
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
            end_time - start_time_);
        WCETMeasurementStore::getInstance().recordBlockTiming(block_id_, duration);
    }

    WCETBlockTimer(const WCETBlockTimer&) = delete;
    WCETBlockTimer& operator=(const WCETBlockTimer&) = delete;

private:
    std::string block_id_;
    std::chrono::high_resolution_clock::time_point start_time_;
};

/**
 * @brief RAII loop iteration counter
 */
class WCETLoopCounter {
public:
    explicit WCETLoopCounter(const std::string& loop_id)
        : loop_id_(loop_id)
        , iteration_count_(0)
        , start_time_(std::chrono::high_resolution_clock::now()) {}

    ~WCETLoopCounter() {
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
            end_time - start_time_);
        WCETMeasurementStore::getInstance().recordLoopIteration(loop_id_, iteration_count_);
        WCETMeasurementStore::getInstance().recordLoopTiming(loop_id_, duration);
    }

    void increment() {
        iteration_count_++;
    }

    size_t count() const {
        return iteration_count_;
    }

    WCETLoopCounter(const WCETLoopCounter&) = delete;
    WCETLoopCounter& operator=(const WCETLoopCounter&) = delete;

private:
    std::string loop_id_;
    size_t iteration_count_;
    std::chrono::high_resolution_clock::time_point start_time_;
};

} // namespace ap
