#pragma once

#include <string>
#include <vector>
#include <map>
#include <set>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <atomic>
#include "timing_analysis_tools.h"
#include "performance_measurement_tools.h"
#include "rtos_integration_specification.h"
#include "certification.h"

namespace ap {

class WCETSampleBuffer {
public:
    explicit WCETSampleBuffer(size_t capacity = 2048);

    void setCapacity(size_t capacity);
    void push_back(double sample);
    std::vector<double> snapshot() const;
    size_t size() const noexcept;
    bool empty() const noexcept;
    std::vector<double>::const_iterator begin() const noexcept;
    std::vector<double>::const_iterator end() const noexcept;

private:
    std::vector<double> samples_;
    size_t capacity_;
    size_t next_index_;
};

/**
 * @brief Advanced Worst-Case Execution Time (WCET) analysis tools for DO-178C certification
 *
 * Implements comprehensive WCET analysis for safety-critical autopilot systems
 * per DO-178C DAL A/B requirements
 */
class WCETAnalysisTools {
public:
    /**
     * @brief WCET Analysis Method
     * 
     * Defines the available analysis methods for WCET estimation
     */
    enum class AnalysisMethod {
        STATIC_ANALYSIS,         // Code path/CFG-based static analysis
        MEASUREMENT_BASED,       // Runtime measurement-based analysis
        HYBRID,                  // Combined static and measurement-based
        ABSTRACT_INTERPRETATION, // Abstract interpretation-based analysis
        PATH_ENUMERATION,        // Path enumeration-based analysis
        AIMD,                    // Implicit Path Enumeration Technique (IPET)
        PROBABILISTIC            // Statistical/probabilistic WCET estimation
    };
    
    /**
     * @brief Code Path Analysis Level
     * 
     * Defines the level of detail for path analysis
     */
    enum class PathAnalysisLevel {
        FUNCTION,      // Function-level path analysis
        BLOCK,         // Basic block-level path analysis 
        INSTRUCTION,   // Instruction-level path analysis
        PIPELINE,      // Pipeline-level analysis (includes CPU pipeline effects)
        CACHE,         // Cache-aware analysis (includes cache effects)
        MEMORY,        // Memory-aware analysis (includes memory access patterns)
        FULL           // Full system path analysis (most comprehensive)
    };
    
    /**
     * @brief Architectural Timing Effects
     * 
     * Defines hardware-specific timing effects to consider
     */
    struct ArchitecturalEffects {
        bool instruction_cache;     // Instruction cache effects
        bool data_cache;            // Data cache effects
        bool pipeline;              // Pipeline effects
        bool branch_prediction;     // Branch prediction effects
        bool speculative_execution; // Speculative execution effects
        bool memory_bus;            // Memory bus contention effects
        bool prefetching;           // Prefetching effects
        bool out_of_order;          // Out-of-order execution effects
        bool multi_core;            // Multi-core interference effects
        bool memory_hierarchy;      // Memory hierarchy effects
    };
    
    /**
     * @brief Code Structure Model
     * 
     * Represents the code structure for analysis
     */
    struct CodeStructureModel {
        struct CodeBlock {
            std::string id;                  // Block identifier
            size_t start_address;            // Start address
            size_t end_address;              // End address
            std::string function_name;       // Function name
            std::string code_snippet;        // Actual code in this block
            double base_wcet;                // Base WCET (no architectural effects)
            std::vector<std::string> next_blocks; // Successor blocks
            bool has_conditional;            // Contains conditional branch
            bool has_loop;                   // Contains loop
            int max_loop_iterations;         // Maximum loop iterations if applicable
            int loop_nesting_level;          // Loop nesting level if applicable
        };
        
        std::map<std::string, CodeBlock> blocks;
        std::set<std::string> entry_points;
        std::map<std::string, std::set<std::string>> edges;
        std::map<std::string, std::set<std::string>> call_graph;
        std::set<std::string> critical_functions;
    };
    
    /**
     * @brief WCET Analysis Options
     * 
     * Configuration options for WCET analysis
     */
    struct AnalysisOptions {
        AnalysisMethod method;            // Analysis method to use
        PathAnalysisLevel level;          // Path analysis level
        ArchitecturalEffects arch_effects; // Architectural effects to consider
        double confidence_level;          // Statistical confidence level (0.0-1.0)
        double safety_margin;             // Safety margin for estimates (0.0-1.0)
        size_t max_paths;                 // Maximum number of paths to analyze
        bool consider_interrupts;         // Consider interrupt effects
        bool consider_context_switches;   // Consider context switch overhead
        bool consider_rtos_overhead;      // Consider RTOS overhead
        double timing_resolution_ns;      // Timing resolution in nanoseconds
        std::vector<std::string> excluded_functions; // Functions to exclude
    };
    
    /**
     * @brief WCET Analysis Result
     * 
     * Result of a WCET analysis
     */
    struct WCETResult {
        std::string function_name;           // Function name
        double wcet_estimate_ns = 0.0;       // WCET estimate in nanoseconds
        double wcet_measured_ns = 0.0;       // Maximum measured execution time in nanoseconds
        double wcet_bound_ns = 0.0;          // Safe upper bound (including safety margin)
        double bcet_ns = 0.0;                // Best-case execution time in nanoseconds
        double average_execution_ns = 0.0;   // Average execution time in nanoseconds
        double median_execution_ns = 0.0;    // Median execution time in nanoseconds
        double standard_deviation_ns = 0.0;  // Standard deviation in nanoseconds
        double safety_margin = 0.0;          // Safety margin applied
        double confidence_level = 0.0;       // Confidence level for the estimate
        AnalysisMethod method_used = AnalysisMethod::HYBRID; // Analysis method used
        std::string worst_case_path;         // Description of the worst-case path
        std::map<std::string, double> path_wcets; // WCET for each analyzed path
        size_t sample_count = 0;             // Number of samples analyzed
        size_t path_count = 0;               // Number of unique paths analyzed
        std::vector<std::string> bottlenecks; // Identified bottlenecks
        bool passes_requirement = false;     // True if WCET meets requirements
        std::string requirement_id;          // Associated requirement ID
    };
    
    /**
     * @brief WCET Requirement
     * 
     * Defines a WCET requirement for a function or component
     */
    struct WCETRequirement {
        std::string requirement_id;          // Requirement identifier
        std::string function_name;           // Function name
        std::string component_name;          // Component name
        double max_allowed_time_ns;          // Maximum allowed execution time in nanoseconds
        DesignAssuranceLevel dal;       // Development assurance level
        std::string description;             // Requirement description
        bool enabled;                        // Whether requirement is enabled
    };
    
    /**
     * @brief WCET Annotation
     * 
     * Source code annotation for WCET analysis
     */
    struct WCETAnnotation {
        enum class AnnotationType {
            LOOP_BOUND,             // Loop bound annotation
            FLOW_CONSTRAINT,        // Flow constraint annotation
            EXECUTION_FREQUENCY,    // Execution frequency annotation
            EXECUTION_TIME,         // Execution time annotation
            MEMORY_ACCESS_PATTERN,  // Memory access pattern annotation
            CACHE_BEHAVIOR,         // Cache behavior annotation
            INFEASIBLE_PATH         // Infeasible path annotation
        };
        
        std::string function_name;           // Function name
        std::string location;                // Location in code (line, block)
        AnnotationType type;                 // Annotation type
        std::string constraint;              // Constraint expression
        std::string rationale;               // Rationale for the annotation
    };
    
    /**
     * @brief WCET Analysis Report
     * 
     * Comprehensive report of WCET analysis results
     */
    struct WCETAnalysisReport {
        std::vector<WCETResult> results;                   // Analysis results for functions
        std::map<std::string, WCETRequirement> requirements; // Requirements mapped by ID
        std::map<std::string, bool> requirement_compliance;  // Compliance status by requirement ID
        std::string summary;                               // Summary of analysis
        bool overall_compliance;                           // Overall compliance status
        std::string report_id;                             // Report identifier
        std::chrono::system_clock::time_point timestamp;   // Report timestamp
        AnalysisOptions options;                           // Analysis options used
    };
    
    /**
     * @brief WCET Analyzer Interface
     * 
     * Interface for WCET analysis algorithms
     */
    class WCETAnalyzerInterface {
    public:
        virtual ~WCETAnalyzerInterface() = default;
        
        /**
         * @brief Initialize the analyzer
         * @param options Analysis options
         * @return true if initialization succeeded
         */
        virtual bool initialize(const AnalysisOptions& options) = 0;
        
        /**
         * @brief Analyze a function
         * @param function_name Function name
         * @param code_model Code structure model
         * @return Analysis result
         */
        virtual WCETResult analyze(const std::string& function_name, 
                                 const CodeStructureModel& code_model) = 0;
        
        /**
         * @brief Get analyzer name
         * @return Analyzer name
         */
        virtual std::string getName() const = 0;
        
        /**
         * @brief Get analyzer description
         * @return Analyzer description
         */
        virtual std::string getDescription() const = 0;
    };

    // Static analyzer implementations
    class StaticWCETAnalyzer;
    class MeasurementBasedWCETAnalyzer;
    class HybridWCETAnalyzer;
    class AbstractInterpretationWCETAnalyzer;
    class PathEnumerationWCETAnalyzer;
    class IPETWCETAnalyzer;
    class ProbabilisticWCETAnalyzer;

public:
    /**
     * @brief Get singleton instance
     * @return WCETAnalysisTools instance
     */
    static WCETAnalysisTools& getInstance();
    
    /**
     * @brief Register a WCET requirement
     * @param requirement WCET requirement
     */
    void registerRequirement(const WCETRequirement& requirement);
    
    /**
     * @brief Add a WCET annotation
     * @param annotation WCET annotation
     */
    void addAnnotation(const WCETAnnotation& annotation);
    
    /**
     * @brief Configure analysis options
     * @param options Analysis options
     */
    void configureAnalysis(const AnalysisOptions& options);
    
    /**
     * @brief Get default analysis options
     * @return Default analysis options
     */
    static AnalysisOptions getDefaultOptions();
    
    /**
     * @brief Get recommended DO-178C DAL A analysis options
     * @return Analysis options suitable for DO-178C DAL A
     */
    static AnalysisOptions getDAL_A_Options();
    
    /**
     * @brief Get recommended DO-178C DAL B analysis options
     * @return Analysis options suitable for DO-178C DAL B
     */
    static AnalysisOptions getDAL_B_Options();
    
    /**
     * @brief Get recommended DO-178C DAL C analysis options
     * @return Analysis options suitable for DO-178C DAL C
     */
    static AnalysisOptions getDAL_C_Options();
    
    /**
     * @brief Record a function execution time
     * @param function_name Function name
     * @param execution_time_ns Execution time in nanoseconds
     * @param execution_path Execution path description
     */
    void recordExecutionTime(const std::string& function_name,
                           double execution_time_ns,
                           const std::string& execution_path = "");

    void prepareRuntimeMonitoring(const std::vector<std::string>& function_names,
                                  size_t sample_capacity = 2048);
    uint64_t getDroppedRuntimeSampleCount() const noexcept;
    
    /**
     * @brief Build code model for a function
     * @param function_name Function name
     * @return Code structure model
     */
    CodeStructureModel buildCodeModel(const std::string& function_name);
    
    /**
     * @brief Analyze a function's WCET
     * @param function_name Function name
     * @param method Analysis method (defaults to configured method)
     * @return WCET analysis result
     */
    WCETResult analyzeFunction(const std::string& function_name,
                             AnalysisMethod method = AnalysisMethod::HYBRID);
    
    /**
     * @brief Analyze WCET for a component
     * @param component_name Component name
     * @return Map of function names to WCET results
     */
    std::map<std::string, WCETResult> analyzeComponent(const std::string& component_name);
    
    /**
     * @brief Analyze WCET for critical autopilot components
     * @return WCET analysis report
     */
    WCETAnalysisReport analyzeAutopilotSystem();
    
    /**
     * @brief Verify a function meets its WCET requirement
     * @param function_name Function name
     * @return true if function meets its WCET requirement
     */
    bool verifyWCETRequirement(const std::string& function_name);
    
    /**
     * @brief Verify all functions meet their WCET requirements
     * @return true if all functions meet their WCET requirements
     */
    bool verifyAllWCETRequirements();
    
    /**
     * @brief Generate a WCET analysis report
     * @param filename Output file name
     */
    void generateWCETReport(const std::string& filename);
    
    /**
     * @brief Generate a DO-178C compliance report
     * @param filename Output file name
     */
    void generateDO178CComplianceReport(const std::string& filename);
    
    /**
     * @brief Export WCET analysis data to CSV
     * @param filename Output file name
     */
    void exportWCETDataToCSV(const std::string& filename);
    
    /**
     * @brief Find execution time bottlenecks
     * @param function_name Function name
     * @return Vector of bottleneck descriptions
     */
    std::vector<std::string> findBottlenecks(const std::string& function_name);
    
    /**
     * @brief Generate optimization recommendations
     * @param function_name Function name
     * @return Vector of optimization recommendations
     */
    std::vector<std::string> generateOptimizationRecommendations(const std::string& function_name);
    
    /**
     * @brief Check if system meets DO-178C timing requirements
     * @return true if system meets DO-178C timing requirements
     */
    bool checkDO178CCompliance();
    
    /**
     * @brief Start real-time WCET monitoring
     */
    void startMonitoring();
    
    /**
     * @brief Stop real-time WCET monitoring
     */
    void stopMonitoring();
    
    /**
     * @brief Get WCET violations
     * @return Map of function names to number of violations
     */
    std::map<std::string, size_t> getWCETViolations() const;
    
private:
    WCETAnalysisTools();
    ~WCETAnalysisTools() = default;
    WCETAnalysisTools(const WCETAnalysisTools&) = delete;
    WCETAnalysisTools& operator=(const WCETAnalysisTools&) = delete;
    
    // Factory method to create the appropriate analyzer
    std::unique_ptr<WCETAnalyzerInterface> createAnalyzer(AnalysisMethod method);
    
    // Internal helper methods
    double computeSafetyMargin(const std::string& function_name, DesignAssuranceLevel dal) const;
    void analyzeLoopBounds(CodeStructureModel& model);
    void resolveInfeasiblePaths(CodeStructureModel& model);
    void applyUserAnnotations(CodeStructureModel& model);
    
    // Implementation-specific analyzers
    WCETResult performStaticAnalysis(const std::string& function_name);
    WCETResult performMeasurementBasedAnalysis(const std::string& function_name);
    WCETResult performHybridAnalysis(const std::string& function_name);
    WCETResult performAbstractInterpretationAnalysis(const std::string& function_name);
    WCETResult performPathEnumerationAnalysis(const std::string& function_name);
    WCETResult performIPETAnalysis(const std::string& function_name);
    WCETResult performProbabilisticAnalysis(const std::string& function_name);
    
    // Data members
    mutable std::mutex data_mutex_;
    AnalysisOptions options_;
    std::map<std::string, WCETRequirement> requirements_;
    std::map<std::string, std::vector<WCETAnnotation>> annotations_;
    std::map<std::string, WCETSampleBuffer> execution_times_;
    std::map<std::string, std::map<std::string, WCETSampleBuffer>> path_execution_times_;
    std::map<std::string, WCETResult> results_cache_;
    std::map<std::string, CodeStructureModel> code_models_;
    
    std::atomic<bool> monitoring_active_;
    std::atomic<uint64_t> dropped_runtime_samples_{0};
    std::map<std::string, size_t> wcet_violations_;
    
    // Integration with existing tools
    TimingAnalysisTools& timing_tools_;
    PerformanceMeasurementTools& perf_tools_;
};

// WCET profiler class for instrumentation
class WCETProfiler {
public:
    WCETProfiler(const std::string& function_name);
    ~WCETProfiler();
    
    void enterBlock(const std::string& block_id);
    void exitBlock(const std::string& block_id);
    void recordLoopIteration(const std::string& loop_id, size_t iteration);
    void recordBranchDecision(const std::string& branch_id, bool taken);
    void recordMemoryAccess(size_t address, bool is_read, size_t size);
    void recordCacheEvent(bool hit, size_t address);
    
private:
    std::string function_name_;
    std::chrono::high_resolution_clock::time_point start_time_;
    std::string current_path_;
    std::map<std::string, std::chrono::high_resolution_clock::time_point> block_start_times_;
    std::map<std::string, double> block_execution_times_;
    std::map<std::string, size_t> loop_iterations_;
    std::vector<std::pair<std::string, bool>> branch_decisions_;
    size_t memory_reads_;
    size_t memory_writes_;
    size_t cache_hits_;
    size_t cache_misses_;
};

// Autopilot-specific WCET analysis
class AutopilotWCETAnalysis {
public:
    /**
     * @brief Initialize WCET analysis for autopilot components
     */
    static void initialize();
    
    /**
     * @brief Register DO-178C DAL A requirements for FCCs
     * @param wcet_tools WCET analysis tools instance
     */
    static void registerFCCRequirements(WCETAnalysisTools& wcet_tools);
    
    /**
     * @brief Register DO-178C DAL B requirements for AFD
     * @param wcet_tools WCET analysis tools instance
     */
    static void registerAFDRequirements(WCETAnalysisTools& wcet_tools);
    
    /**
     * @brief Register DO-178C DAL B requirements for sensor interfaces
     * @param wcet_tools WCET analysis tools instance
     */
    static void registerSensorRequirements(WCETAnalysisTools& wcet_tools);
    
    /**
     * @brief Register DO-178C DAL A requirements for FEP
     * @param wcet_tools WCET analysis tools instance
     */
    static void registerFEPRequirements(WCETAnalysisTools& wcet_tools);
    
    /**
     * @brief Register DO-178C DAL A requirements for stall protection
     * @param wcet_tools WCET analysis tools instance
     */
    static void registerStallProtectionRequirements(WCETAnalysisTools& wcet_tools);
    
    /**
     * @brief Run WCET analysis test suite
     * @param report_file Output report file
     */
    static void runWCETAnalysisTestSuite(const std::string& report_file);
};

// Utility macros for WCET analysis
#define WCET_PROFILER(function) \
    WCETProfiler _wcet_profiler(function)

#define WCET_ENTER_BLOCK(block) \
    _wcet_profiler.enterBlock(block)

#define WCET_EXIT_BLOCK(block) \
    _wcet_profiler.exitBlock(block)

#define WCET_LOOP_ITERATION(loop, iter) \
    _wcet_profiler.recordLoopIteration(loop, iter)

#define WCET_BRANCH(branch, taken) \
    _wcet_profiler.recordBranchDecision(branch, taken)

#define WCET_ANNOTATE_LOOP_BOUND(loop, max_iterations) \
    static_assert(max_iterations > 0, "Loop bound must be positive"); \
    /* Annotation processed by static analyzer */

#define WCET_ANNOTATE_INFEASIBLE_PATH(path_description) \
    /* Annotation processed by static analyzer */

} // namespace ap
