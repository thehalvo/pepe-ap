#pragma once

#include <string>
#include <vector>
#include <map>
#include <set>
#include <memory>
#include <stack>
#include <optional>
#include <chrono>
#include "certification.h"
#include "wcet_analysis_tools.h"
#include "static_memory_allocation_proof.h"

namespace ap {

/**
 * @brief Comprehensive Stack Depth Analysis for DO-178C certification
 *
 * Provides formal analysis of stack usage patterns to ensure bounded stack depth
 * and prevent stack overflow in safety-critical autopilot systems
 */
class StackDepthAnalysis {
public:
    /**
     * @brief Stack analysis method
     */
    enum class AnalysisMethod {
        STATIC_ANALYSIS,      // Static call graph analysis
        DYNAMIC_PROFILING,    // Runtime stack profiling
        HYBRID_ANALYSIS,      // Combined static and dynamic
        ABSTRACT_INTERPRETATION, // Abstract interpretation
        MODEL_BASED,          // Model-based analysis
        WORST_CASE_SIMULATION // Worst-case path simulation
    };

    /**
     * @brief Stack usage type
     */
    enum class StackUsageType {
        FUNCTION_FRAME,       // Function stack frame
        LOCAL_VARIABLES,      // Local variable storage
        PARAMETERS,           // Function parameters
        RETURN_ADDRESS,       // Return address storage
        SAVED_REGISTERS,      // Callee-saved registers
        ALIGNMENT_PADDING,    // Alignment padding
        ALLOCA_DYNAMIC,       // Dynamic stack allocation (alloca)
        INTERRUPT_CONTEXT     // Interrupt context save
    };

    /**
     * @brief Function stack profile
     */
    struct FunctionStackProfile {
        std::string function_name;
        std::string source_file;
        size_t line_number;
        size_t frame_size_bytes;        // Total frame size
        size_t local_variables_size;    // Local variables
        size_t parameters_size;         // Parameters
        size_t saved_registers_size;    // Saved registers
        size_t alignment_padding;       // Padding bytes
        bool uses_alloca;               // Uses dynamic allocation
        bool is_recursive;              // Recursive function
        bool is_interrupt_handler;      // ISR function
        size_t max_call_depth;          // Maximum call depth
        std::vector<std::string> callees; // Functions called
        std::map<StackUsageType, size_t> usage_breakdown;
    };

    /**
     * @brief Call graph edge
     */
    struct CallGraphEdge {
        std::string caller;
        std::string callee;
        bool is_conditional;      // Conditional call
        bool is_indirect;         // Through function pointer
        bool is_recursive;        // Forms recursion
        double call_probability;  // Probability of call
        std::string condition;    // Call condition
    };

    /**
     * @brief Call path analysis
     */
    struct CallPath {
        std::vector<std::string> functions;  // Function sequence
        size_t total_stack_usage;            // Total stack usage
        bool contains_recursion;             // Has recursion
        bool contains_indirect_calls;        // Has indirect calls
        std::map<std::string, size_t> function_depths; // Depth of each function
        double path_probability;             // Path execution probability
        std::string worst_case_scenario;     // Scenario description
    };

    /**
     * @brief Stack depth result
     */
    struct StackDepthResult {
        std::string root_function;           // Analysis root
        size_t worst_case_stack_depth;       // Worst-case depth in bytes
        size_t average_stack_depth;          // Average depth
        size_t measured_peak_depth;          // Measured peak (if available)
        CallPath worst_case_path;            // Worst-case call path
        std::vector<CallPath> critical_paths; // All critical paths
        std::map<std::string, FunctionStackProfile> function_profiles;
        size_t interrupt_overhead;           // Interrupt context overhead
        size_t rtos_overhead;                // RTOS context switch overhead
        bool meets_requirements;             // Meets stack requirements
        std::vector<std::string> violations; // Requirement violations
    };

    /**
     * @brief Stack requirement
     */
    struct StackRequirement {
        std::string id;
        std::string description;
        std::string scope;              // Function/component/system
        size_t max_stack_bytes;         // Maximum allowed stack
        size_t warning_threshold_bytes; // Warning threshold
        DevelopmentAssuranceLevel dal;
        bool include_interrupt_overhead;
        bool include_rtos_overhead;
    };

    /**
     * @brief Stack analysis options
     */
    struct AnalysisOptions {
        AnalysisMethod method;
        bool analyze_indirect_calls;     // Analyze function pointers
        bool analyze_interrupts;         // Include ISR analysis
        bool analyze_rtos_tasks;         // Include RTOS tasks
        bool detect_recursion;           // Detect recursive calls
        bool include_library_functions;  // Include library calls
        size_t max_call_depth;           // Maximum depth to analyze
        size_t stack_alignment;          // Stack alignment requirement
        std::set<std::string> entry_points; // Analysis entry points
        std::set<std::string> excluded_functions; // Functions to exclude
    };

    /**
     * @brief Stack certification report
     */
    struct StackCertificationReport {
        std::map<std::string, StackDepthResult> component_results;
        std::map<std::string, StackRequirement> requirements;
        std::map<std::string, bool> requirement_compliance;
        size_t system_worst_case_stack;
        size_t allocated_stack_size;
        double stack_utilization_percent;
        bool all_requirements_met;
        std::vector<std::string> high_stack_functions;
        std::vector<CallPath> critical_system_paths;
        std::chrono::system_clock::time_point analysis_time;
        std::string certification_status;
    };

    /**
     * @brief Runtime stack monitor data
     */
    struct RuntimeStackData {
        std::string task_name;
        size_t current_usage;
        size_t peak_usage;
        size_t allocated_size;
        double utilization_percent;
        std::chrono::steady_clock::time_point last_update;
        std::vector<std::pair<std::chrono::steady_clock::time_point, size_t>> usage_history;
    };

public:
    /**
     * @brief Get singleton instance
     */
    static StackDepthAnalysis& getInstance();

    /**
     * @brief Configure analysis options
     */
    void configure(const AnalysisOptions& options);

    /**
     * @brief Register stack requirement
     */
    void registerRequirement(const StackRequirement& requirement);

    /**
     * @brief Analyze function stack usage
     * @param function_name Function to analyze
     * @return Function stack profile
     */
    FunctionStackProfile analyzeFunction(const std::string& function_name);

    /**
     * @brief Build call graph
     * @param entry_points Entry point functions
     * @return Vector of call graph edges
     */
    std::vector<CallGraphEdge> buildCallGraph(
        const std::vector<std::string>& entry_points);

    /**
     * @brief Analyze stack depth from entry point
     * @param entry_point Entry point function
     * @return Stack depth analysis result
     */
    StackDepthResult analyzeStackDepth(const std::string& entry_point);

    /**
     * @brief Find worst-case stack path
     * @param entry_point Entry point
     * @return Worst-case call path
     */
    CallPath findWorstCasePath(const std::string& entry_point);

    /**
     * @brief Detect recursive call chains
     * @return Vector of recursive call paths
     */
    std::vector<CallPath> detectRecursion();

    /**
     * @brief Analyze interrupt stack usage
     * @return Map of ISR to stack usage
     */
    std::map<std::string, size_t> analyzeInterruptStackUsage();

    /**
     * @brief Verify stack requirements
     * @param component Component name
     * @return true if requirements met
     */
    bool verifyStackRequirements(const std::string& component);

    /**
     * @brief Generate stack depth report
     * @param output_path Output file path
     */
    void generateStackReport(const std::string& output_path);

    /**
     * @brief Generate DO-178C certification evidence
     * @return Stack certification report
     */
    StackCertificationReport generateCertificationEvidence();

    /**
     * @brief Calculate safety margin
     * @param measured_stack Measured stack usage
     * @param dal DAL level
     * @return Recommended safety margin
     */
    size_t calculateSafetyMargin(size_t measured_stack, 
                                DevelopmentAssuranceLevel dal);

    /**
     * @brief Monitor runtime stack usage
     * @param enable Enable/disable monitoring
     */
    void enableRuntimeMonitoring(bool enable);

    /**
     * @brief Get runtime stack data
     * @return Map of task to runtime data
     */
    std::map<std::string, RuntimeStackData> getRuntimeStackData();

    /**
     * @brief Check for stack overflow risk
     * @param function_name Function name
     * @return Risk assessment
     */
    std::string assessStackOverflowRisk(const std::string& function_name);

    /**
     * @brief Optimize stack usage
     * @param function_name Function to optimize
     * @return Optimization suggestions
     */
    std::vector<std::string> suggestStackOptimizations(
        const std::string& function_name);

    /**
     * @brief Verify autopilot stack usage
     * @return true if all components pass
     */
    bool verifyAutopilotStackUsage();

private:
    StackDepthAnalysis();
    ~StackDepthAnalysis() = default;
    StackDepthAnalysis(const StackDepthAnalysis&) = delete;
    StackDepthAnalysis& operator=(const StackDepthAnalysis&) = delete;

    // Implementation methods
    size_t analyzeStackFrame(const std::string& function_name);
    void buildCallGraphRecursive(const std::string& function,
                                std::set<std::string>& visited,
                                std::vector<CallGraphEdge>& edges);
    size_t computePathStackUsage(const CallPath& path);
    void findAllPaths(const std::string& start,
                     const std::string& current,
                     std::vector<std::string>& current_path,
                     std::vector<CallPath>& all_paths,
                     std::set<std::string>& visited);
    bool detectCycle(const std::string& function,
                    std::set<std::string>& visited,
                    std::set<std::string>& rec_stack);
    
    // Helper methods
    bool isIndirectCall(const std::string& call_site);
    bool isInterruptHandler(const std::string& function_name);
    size_t getArchitectureOverhead();
    size_t getRTOSContextSize();
    void annotateStackUsage(FunctionStackProfile& profile);
    
    // Data members
    mutable std::mutex mutex_;
    AnalysisOptions options_;
    std::map<std::string, StackRequirement> requirements_;
    std::map<std::string, FunctionStackProfile> function_profiles_;
    std::vector<CallGraphEdge> call_graph_;
    std::map<std::string, StackDepthResult> analysis_results_;
    std::map<std::string, RuntimeStackData> runtime_data_;
    std::atomic<bool> monitoring_enabled_;
    
    // Integration with other tools
    WCETAnalysisTools& wcet_tools_;
    StaticMemoryAllocationProof& memory_proof_;
};

/**
 * @brief Stack guard implementation
 */
class StackGuard {
public:
    /**
     * @brief Initialize stack guard
     * @param stack_base Stack base address
     * @param stack_size Stack size
     * @param guard_size Guard region size
     */
    StackGuard(void* stack_base, size_t stack_size, size_t guard_size = 256);
    
    /**
     * @brief Check stack integrity
     * @return true if stack is intact
     */
    bool checkIntegrity() const;
    
    /**
     * @brief Get current stack usage
     * @return Current stack usage in bytes
     */
    size_t getCurrentUsage() const;
    
    /**
     * @brief Get peak stack usage
     * @return Peak stack usage in bytes
     */
    size_t getPeakUsage() const;
    
    /**
     * @brief Reset peak usage tracking
     */
    void resetPeakUsage();
    
private:
    void* stack_base_;
    size_t stack_size_;
    size_t guard_size_;
    mutable size_t peak_usage_;
    static constexpr uint32_t GUARD_PATTERN = 0xDEADBEEF;
};

/**
 * @brief Autopilot stack depth verification
 */
class AutopilotStackVerification {
public:
    /**
     * @brief Define stack requirements for FCC
     */
    static void defineFCCStackRequirements(StackDepthAnalysis& analyzer);
    
    /**
     * @brief Define stack requirements for sensor fusion
     */
    static void defineSensorFusionRequirements(StackDepthAnalysis& analyzer);
    
    /**
     * @brief Define stack requirements for FEP
     */
    static void defineFEPRequirements(StackDepthAnalysis& analyzer);
    
    /**
     * @brief Verify all autopilot stack requirements
     * @return true if all requirements met
     */
    static bool verifyAllRequirements();
    
    /**
     * @brief Generate stack analysis certification package
     * @param output_dir Output directory
     */
    static void generateCertificationPackage(const std::string& output_dir);
};

/**
 * @brief Stack usage profiler RAII helper
 */
class StackUsageProfiler {
public:
    explicit StackUsageProfiler(const std::string& function_name);
    ~StackUsageProfiler();
    
private:
    std::string function_name_;
    void* stack_pointer_;
    std::chrono::high_resolution_clock::time_point start_time_;
};

// Macro for automatic stack profiling
#define STACK_PROFILE() \
    StackUsageProfiler _stack_profiler(__FUNCTION__)

} // namespace ap