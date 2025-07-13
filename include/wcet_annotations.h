#pragma once

#include "wcet_analysis_tools.h"
#include <string>
#include <chrono>
#include <atomic>
#include <memory>
#include <functional>
#include <map>
#include <vector>

namespace ap {

/**
 * @brief WCET Annotation Macros
 * 
 * These macros allow developers to annotate code with WCET-relevant information
 * for static analysis and accurate WCET bounds computation.
 */

/**
 * @brief Annotate a loop with its maximum bound
 * @param loop_id Unique identifier for the loop
 * @param max_iterations Maximum number of iterations
 */
#define WCET_LOOP_BOUND(loop_id, max_iterations) \
    static_assert((max_iterations) > 0, "Loop bound must be positive"); \
    ap::WCETAnnotationHelper::annotateLoopBound(loop_id, max_iterations)

/**
 * @brief Annotate a path as infeasible
 * @param path_id Path identifier
 * @param condition Condition that makes the path infeasible
 */
#define WCET_INFEASIBLE_PATH(path_id, condition) \
    ap::WCETAnnotationHelper::annotateInfeasiblePath(path_id, #condition)

/**
 * @brief Annotate memory access patterns
 * @param pattern_id Pattern identifier
 * @param access_type Memory access type description
 */
#define WCET_MEMORY_PATTERN(pattern_id, access_type) \
    ap::WCETAnnotationHelper::annotateMemoryPattern(pattern_id, access_type)

/**
 * @brief Annotate execution frequency
 * @param block_id Block identifier
 * @param frequency Execution frequency
 */
#define WCET_EXECUTION_FREQ(block_id, frequency) \
    ap::WCETAnnotationHelper::annotateExecutionFrequency(block_id, frequency)

/**
 * @brief Annotate branch probability
 * @param branch_id Branch identifier
 * @param true_prob Probability of the true branch (0.0-1.0)
 */
#define WCET_BRANCH_PROB(branch_id, true_prob) \
    ap::WCETAnnotationHelper::annotateBranchProbability(branch_id, true_prob)

/**
 * @brief Start WCET measurement for a function
 * @param function_name Function name
 */
#define WCET_MEASURE_FUNCTION(function_name) \
    auto _wcet_profiler_##function_name = ap::WCETMeasurement::startFunction(#function_name)

/**
 * @brief End WCET measurement for a function
 * @param function_name Function name
 */
#define WCET_END_FUNCTION(function_name) \
    ap::WCETMeasurement::endFunction(_wcet_profiler_##function_name)

/**
 * @brief Mark the start of a code block for WCET measurement
 * @param block_id Block identifier
 */
#define WCET_BLOCK_START(block_id) \
    auto _wcet_block_##block_id = ap::WCETMeasurement::startBlock(#block_id)

/**
 * @brief Mark the end of a code block for WCET measurement
 * @param block_id Block identifier
 */
#define WCET_BLOCK_END(block_id) \
    ap::WCETMeasurement::endBlock(_wcet_block_##block_id)

/**
 * @brief Record a branch decision for WCET analysis
 * @param branch_id Branch identifier
 * @param taken True if the branch was taken
 */
#define WCET_RECORD_BRANCH(branch_id, taken) \
    ap::WCETMeasurement::recordBranch(#branch_id, taken)

/**
 * @brief Start loop iteration tracking
 * @param loop_id Loop identifier
 */
#define WCET_LOOP_START(loop_id) \
    auto _wcet_loop_##loop_id = ap::WCETMeasurement::startLoop(#loop_id)

/**
 * @brief End loop iteration tracking
 * @param loop_id Loop identifier
 */
#define WCET_LOOP_END(loop_id) \
    ap::WCETMeasurement::endLoop(_wcet_loop_##loop_id)

/**
 * @brief Record a loop iteration
 * @param loop_id Loop identifier
 * @param iteration Iteration number
 */
#define WCET_LOOP_ITERATION(loop_id, iteration) \
    ap::WCETMeasurement::recordLoopIteration(#loop_id, iteration)

/**
 * @brief Record a memory access for cache analysis
 * @param address Memory address
 * @param is_read True for read, false for write
 * @param size Access size in bytes
 */
#define WCET_MEMORY_ACCESS(address, is_read, size) \
    ap::WCETMeasurement::recordMemoryAccess(address, is_read, size)

/**
 * @brief Record a cache event for cache analysis
 * @param hit True for cache hit, false for cache miss
 * @param address Memory address
 */
#define WCET_CACHE_EVENT(hit, address) \
    ap::WCETMeasurement::recordCacheEvent(hit, address)

/**
 * @brief Helper class for WCET annotations
 * 
 * This class provides static methods to register annotations with the WCET analysis system.
 */
class WCETAnnotationHelper {
public:
    /**
     * @brief Annotate a loop with its maximum bound
     * @param loop_id Unique identifier for the loop
     * @param max_iterations Maximum number of iterations
     */
    static void annotateLoopBound(const std::string& loop_id, int max_iterations) {
        WCETAnalysisTools::WCETAnnotation annotation;
        annotation.function_name = getCurrentFunction();
        annotation.location = loop_id;
        annotation.type = WCETAnalysisTools::WCETAnnotation::AnnotationType::LOOP_BOUND;
        annotation.constraint = std::to_string(max_iterations);
        annotation.rationale = "Developer-specified loop bound";
        
        WCETAnalysisTools::getInstance().addAnnotation(annotation);
    }
    
    /**
     * @brief Annotate a path as infeasible
     * @param path_id Path identifier
     * @param condition Condition that makes the path infeasible
     */
    static void annotateInfeasiblePath(const std::string& path_id, const std::string& condition) {
        WCETAnalysisTools::WCETAnnotation annotation;
        annotation.function_name = getCurrentFunction();
        annotation.location = path_id;
        annotation.type = WCETAnalysisTools::WCETAnnotation::AnnotationType::INFEASIBLE_PATH;
        annotation.constraint = condition;
        annotation.rationale = "Developer-specified infeasible path";
        
        WCETAnalysisTools::getInstance().addAnnotation(annotation);
    }
    
    /**
     * @brief Annotate memory access patterns
     * @param pattern_id Pattern identifier
     * @param access_type Memory access type description
     */
    static void annotateMemoryPattern(const std::string& pattern_id, const std::string& access_type) {
        WCETAnalysisTools::WCETAnnotation annotation;
        annotation.function_name = getCurrentFunction();
        annotation.location = pattern_id;
        annotation.type = WCETAnalysisTools::WCETAnnotation::AnnotationType::MEMORY_ACCESS_PATTERN;
        annotation.constraint = access_type;
        annotation.rationale = "Developer-specified memory access pattern";
        
        WCETAnalysisTools::getInstance().addAnnotation(annotation);
    }
    
    /**
     * @brief Annotate execution frequency
     * @param block_id Block identifier
     * @param frequency Execution frequency
     */
    static void annotateExecutionFrequency(const std::string& block_id, double frequency) {
        WCETAnalysisTools::WCETAnnotation annotation;
        annotation.function_name = getCurrentFunction();
        annotation.location = block_id;
        annotation.type = WCETAnalysisTools::WCETAnnotation::AnnotationType::EXECUTION_FREQUENCY;
        annotation.constraint = std::to_string(frequency);
        annotation.rationale = "Developer-specified execution frequency";
        
        WCETAnalysisTools::getInstance().addAnnotation(annotation);
    }
    
    /**
     * @brief Annotate branch probability
     * @param branch_id Branch identifier
     * @param true_prob Probability of the true branch (0.0-1.0)
     */
    static void annotateBranchProbability(const std::string& branch_id, double true_prob) {
        WCETAnalysisTools::WCETAnnotation annotation;
        annotation.function_name = getCurrentFunction();
        annotation.location = branch_id;
        annotation.type = WCETAnalysisTools::WCETAnnotation::AnnotationType::FLOW_CONSTRAINT;
        annotation.constraint = std::to_string(true_prob);
        annotation.rationale = "Developer-specified branch probability";
        
        WCETAnalysisTools::getInstance().addAnnotation(annotation);
    }
    
private:
    /**
     * @brief Get the current function name
     * 
     * In a real implementation, this would use compiler intrinsics
     * or thread-local storage to track the current function.
     * For this prototype, we'll use a placeholder.
     * 
     * @return Current function name
     */
    static std::string getCurrentFunction() {
        return "Unknown"; // Placeholder
    }
};

/**
 * @brief WCET Measurement class
 * 
 * This class provides methods to measure WCET during runtime.
 */
class WCETMeasurement {
public:
    /**
     * @brief Function measurement handle
     */
    struct FunctionHandle {
        std::string function_name;
        std::chrono::high_resolution_clock::time_point start_time;
        std::string execution_path;
    };
    
    /**
     * @brief Block measurement handle
     */
    struct BlockHandle {
        std::string block_id;
        std::chrono::high_resolution_clock::time_point start_time;
    };
    
    /**
     * @brief Loop measurement handle
     */
    struct LoopHandle {
        std::string loop_id;
        size_t iterations;
        std::chrono::high_resolution_clock::time_point start_time;
    };
    
    /**
     * @brief Start measuring a function
     * @param function_name Function name
     * @return Function handle
     */
    static FunctionHandle startFunction(const std::string& function_name) {
        FunctionHandle handle;
        handle.function_name = function_name;
        handle.start_time = std::chrono::high_resolution_clock::now();
        handle.execution_path = function_name + "::entry";
        return handle;
    }
    
    /**
     * @brief End measuring a function
     * @param handle Function handle
     */
    static void endFunction(const FunctionHandle& handle) {
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            end_time - handle.start_time).count();
        
        WCETAnalysisTools::getInstance().recordExecutionTime(
            handle.function_name, 
            static_cast<double>(duration_ns), 
            handle.execution_path);
    }
    
    /**
     * @brief Start measuring a block
     * @param block_id Block identifier
     * @return Block handle
     */
    static BlockHandle startBlock(const std::string& block_id) {
        BlockHandle handle;
        handle.block_id = block_id;
        handle.start_time = std::chrono::high_resolution_clock::now();
        return handle;
    }
    
    /**
     * @brief End measuring a block
     * @param handle Block handle
     */
    static void endBlock(const BlockHandle& handle) {
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            end_time - handle.start_time).count();
        
        // This would record block timing in a real implementation
    }
    
    /**
     * @brief Start tracking a loop
     * @param loop_id Loop identifier
     * @return Loop handle
     */
    static LoopHandle startLoop(const std::string& loop_id) {
        LoopHandle handle;
        handle.loop_id = loop_id;
        handle.iterations = 0;
        handle.start_time = std::chrono::high_resolution_clock::now();
        return handle;
    }
    
    /**
     * @brief End tracking a loop
     * @param handle Loop handle
     */
    static void endLoop(const LoopHandle& handle) {
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            end_time - handle.start_time).count();
        
        // This would record loop timing in a real implementation
    }
    
    /**
     * @brief Record a loop iteration
     * @param loop_id Loop identifier
     * @param iteration Iteration number
     */
    static void recordLoopIteration(const std::string& loop_id, size_t iteration) {
        // This would record loop iteration in a real implementation
    }
    
    /**
     * @brief Record a branch decision
     * @param branch_id Branch identifier
     * @param taken Whether the branch was taken
     */
    static void recordBranch(const std::string& branch_id, bool taken) {
        // This would record branch decision in a real implementation
    }
    
    /**
     * @brief Record a memory access
     * @param address Memory address
     * @param is_read Whether this is a read or write
     * @param size Access size in bytes
     */
    static void recordMemoryAccess(size_t address, bool is_read, size_t size) {
        // This would record memory access in a real implementation
    }
    
    /**
     * @brief Record a cache event
     * @param hit Whether this was a cache hit or miss
     * @param address Memory address
     */
    static void recordCacheEvent(bool hit, size_t address) {
        // This would record cache event in a real implementation
    }
};

/**
 * @brief Instrumentation helper for WCET analysis
 * 
 * This class provides automatic instrumentation for WCET measurement.
 */
class WCETInstrumentation {
public:
    /**
     * @brief Instrument a function for WCET analysis
     * @param function_name Function name
     */
    static void instrumentFunction(const std::string& function_name) {
        // This would insert instrumentation in a real implementation
    }
    
    /**
     * @brief Instrument a loop for WCET analysis
     * @param loop_id Loop identifier
     */
    static void instrumentLoop(const std::string& loop_id) {
        // This would insert instrumentation in a real implementation
    }
    
    /**
     * @brief Instrument a branch for WCET analysis
     * @param branch_id Branch identifier
     */
    static void instrumentBranch(const std::string& branch_id) {
        // This would insert instrumentation in a real implementation
    }
    
    /**
     * @brief Instrument memory accesses for WCET analysis
     * @param address_range Address range to instrument
     */
    static void instrumentMemoryAccess(const std::string& address_range) {
        // This would insert instrumentation in a real implementation
    }
    
    /**
     * @brief Instrument cache accesses for WCET analysis
     */
    static void instrumentCacheAccess() {
        // This would insert instrumentation in a real implementation
    }
};

} // namespace ap