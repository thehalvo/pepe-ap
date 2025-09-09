#pragma once

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include "wcet_analysis_tools.h"
#include "certification.h"

namespace ap {

/**
 * @brief WCET Tool Integration Interface for DO-178C certification
 *
 * Provides integration with industry-standard WCET analysis tools including
 * AbsInt aiT, Rapita RapiTime, Otawa, Bound-T, and SWEET
 */
class WCETToolIntegration {
public:
    /**
     * @brief Supported WCET analysis tools
     */
    enum class WCETTool {
        ABSINT_AIT,      // AbsInt aiT - Industry-leading commercial tool
        RAPITA_RAPIDTIME, // Rapita RapiTime - Measurement-based analysis
        OTAWA,           // OTAWA - Open-source static analysis
        BOUND_T,         // Bound-T - Target-specific static analysis
        SWEET,           // SWEET - ALF-based static analysis
        TACLE_BENCH,     // TACLe benchmark suite integration
        CUSTOM           // Custom tool integration
    };

    /**
     * @brief Tool configuration for specific analysis
     */
    struct ToolConfiguration {
        WCETTool tool;
        std::string tool_path;           // Path to tool executable
        std::string config_file;         // Tool-specific configuration file
        std::string target_processor;    // Target processor specification
        std::string compiler_info;       // Compiler and optimization info
        std::map<std::string, std::string> tool_options; // Tool-specific options
        bool enable_cache_analysis;      // Enable cache behavior analysis
        bool enable_pipeline_analysis;   // Enable pipeline analysis
        bool enable_branch_prediction;   // Enable branch prediction analysis
        int analysis_precision_level;    // 1=fast, 2=normal, 3=precise
    };

    /**
     * @brief WCET tool analysis result
     */
    struct ToolAnalysisResult {
        WCETTool tool_used;
        std::string function_name;
        double wcet_cycles;              // WCET in CPU cycles
        double wcet_time_ns;             // WCET in nanoseconds
        double bcet_cycles;              // BCET in CPU cycles  
        double bcet_time_ns;             // BCET in nanoseconds
        std::string analysis_log;        // Tool output/log
        std::string flow_facts;          // Flow facts used in analysis
        std::string call_graph;          // Call graph representation
        std::vector<std::string> annotations_used; // Annotations from source
        bool analysis_successful;
        std::string error_message;
        std::chrono::system_clock::time_point timestamp;
    };

    /**
     * @brief Processor timing model for WCET analysis
     */
    struct ProcessorTimingModel {
        std::string processor_name;      // e.g., "ARM Cortex-A72"
        double clock_frequency_mhz;      // Processor clock frequency
        int instruction_cache_size_kb;   // I-cache size
        int data_cache_size_kb;          // D-cache size
        int cache_line_size_bytes;       // Cache line size
        int pipeline_stages;             // Number of pipeline stages
        bool has_branch_prediction;      // Branch prediction support
        bool has_out_of_order_execution; // Out-of-order execution
        std::map<std::string, int> instruction_cycles; // Instruction timing
    };

    /**
     * @brief Source code annotation for WCET tools
     */
    struct SourceAnnotation {
        enum class Type {
            LOOP_BOUND,          // #pragma wcet_loopbound(min, max)
            FLOW_CONSTRAINT,     // #pragma wcet_flow
            NO_INLINE,          // #pragma wcet_no_inline
            SCOPE_MARKER,       // #pragma wcet_scope
            MEMORY_REGION,      // #pragma wcet_memory
            CACHE_BEHAVIOR      // #pragma wcet_cache
        };
        
        Type type;
        std::string file_path;
        int line_number;
        std::string annotation_text;
        std::map<std::string, std::string> parameters;
    };

    /**
     * @brief WCET measurement point for hybrid analysis
     */
    struct MeasurementPoint {
        std::string point_id;
        std::string function_name;
        std::string description;
        std::function<void()> start_callback;
        std::function<void()> end_callback;
        bool hardware_trace_enabled;
    };

public:
    /**
     * @brief Get singleton instance
     */
    static WCETToolIntegration& getInstance();

    /**
     * @brief Configure a WCET analysis tool
     * @param config Tool configuration
     * @return true if configuration successful
     */
    bool configureTool(const ToolConfiguration& config);

    /**
     * @brief Set processor timing model
     * @param model Processor timing model
     */
    void setProcessorModel(const ProcessorTimingModel& model);

    /**
     * @brief Add source code annotation
     * @param annotation Source annotation
     */
    void addSourceAnnotation(const SourceAnnotation& annotation);

    /**
     * @brief Parse annotations from source file
     * @param file_path Source file path
     * @return Vector of parsed annotations
     */
    std::vector<SourceAnnotation> parseSourceAnnotations(const std::string& file_path);

    /**
     * @brief Run WCET analysis using configured tool
     * @param function_name Function to analyze
     * @param source_file Source file containing function
     * @param tool Tool to use (defaults to configured)
     * @return Analysis result
     */
    ToolAnalysisResult runAnalysis(
        const std::string& function_name,
        const std::string& source_file,
        WCETTool tool = WCETTool::ABSINT_AIT);

    /**
     * @brief Run comparative analysis with multiple tools
     * @param function_name Function to analyze
     * @param source_file Source file
     * @param tools List of tools to use
     * @return Map of tool to result
     */
    std::map<WCETTool, ToolAnalysisResult> runComparativeAnalysis(
        const std::string& function_name,
        const std::string& source_file,
        const std::vector<WCETTool>& tools);

    /**
     * @brief Generate tool-specific configuration files
     * @param output_dir Output directory
     */
    void generateToolConfigs(const std::string& output_dir);

    /**
     * @brief Generate ALF (SWEET) format from binary
     * @param binary_path Path to binary
     * @param output_file Output ALF file
     * @return true if successful
     */
    bool generateALFFormat(const std::string& binary_path, 
                          const std::string& output_file);

    /**
     * @brief Generate flow facts for analysis tools
     * @param function_name Function name
     * @return Flow facts in tool-specific format
     */
    std::string generateFlowFacts(const std::string& function_name);

    /**
     * @brief Import measurement data for hybrid analysis
     * @param trace_file Hardware trace file
     * @param format Trace format (e.g., "nexus", "etm")
     * @return true if import successful
     */
    bool importMeasurementData(const std::string& trace_file,
                              const std::string& format);

    /**
     * @brief Add measurement point for runtime analysis
     * @param point Measurement point definition
     */
    void addMeasurementPoint(const MeasurementPoint& point);

    /**
     * @brief Generate DO-178C WCET analysis report
     * @param results Analysis results
     * @param output_file Output file path
     */
    void generateDO178CReport(const std::vector<ToolAnalysisResult>& results,
                             const std::string& output_file);

    /**
     * @brief Validate WCET results against requirements
     * @param results Analysis results
     * @param requirements WCET requirements
     * @return Validation report
     */
    std::string validateResults(
        const std::vector<ToolAnalysisResult>& results,
        const std::map<std::string, WCETAnalysisTools::WCETRequirement>& requirements);

    /**
     * @brief Export results to standard format
     * @param results Analysis results
     * @param format Export format ("xml", "json", "csv")
     * @param output_file Output file
     */
    void exportResults(const std::vector<ToolAnalysisResult>& results,
                      const std::string& format,
                      const std::string& output_file);

private:
    WCETToolIntegration();
    ~WCETToolIntegration() = default;
    WCETToolIntegration(const WCETToolIntegration&) = delete;
    WCETToolIntegration& operator=(const WCETToolIntegration&) = delete;

    // Tool-specific interfaces
    ToolAnalysisResult runAbsIntAiT(const std::string& function_name,
                                    const std::string& source_file);
    ToolAnalysisResult runRapitaRapiTime(const std::string& function_name,
                                         const std::string& source_file);
    ToolAnalysisResult runOTAWA(const std::string& function_name,
                                const std::string& source_file);
    ToolAnalysisResult runBoundT(const std::string& function_name,
                                 const std::string& source_file);
    ToolAnalysisResult runSWEET(const std::string& function_name,
                                const std::string& source_file);

    // Helper methods
    std::string generateAiTAnnotations(const std::string& function_name);
    std::string generateRapiTimeConfig(const std::string& function_name);
    std::string generateOTAWAScript(const std::string& function_name);
    bool executeToolCommand(const std::string& command,
                           std::string& output,
                           std::string& error);

    // Data members
    std::map<WCETTool, ToolConfiguration> tool_configs_;
    ProcessorTimingModel processor_model_;
    std::vector<SourceAnnotation> annotations_;
    std::map<std::string, MeasurementPoint> measurement_points_;
    std::map<std::string, std::vector<double>> measurement_data_;
};

/**
 * @brief WCET annotation macros for source code
 */
#define WCET_LOOP_BOUND(min, max) \
    _Pragma("wcet_loopbound(" #min ", " #max ")")

#define WCET_FLOW_CONSTRAINT(constraint) \
    _Pragma("wcet_flow(" #constraint ")")

#define WCET_NO_INLINE \
    _Pragma("wcet_no_inline")

#define WCET_SCOPE(name) \
    _Pragma("wcet_scope(" #name ")")

#define WCET_MEMORY_REGION(region) \
    _Pragma("wcet_memory(" #region ")")

#define WCET_CACHE_BEHAVIOR(behavior) \
    _Pragma("wcet_cache(" #behavior ")")

/**
 * @brief WCET tool launcher for certification workflows
 */
class WCETToolLauncher {
public:
    /**
     * @brief Launch WCET analysis for FCC components
     */
    static void analyzeFCCComponents();

    /**
     * @brief Launch WCET analysis for AFD components
     */
    static void analyzeAFDComponents();

    /**
     * @brief Launch WCET analysis for sensor fusion
     */
    static void analyzeSensorFusion();

    /**
     * @brief Launch WCET analysis for FEP
     */
    static void analyzeFEPComponents();

    /**
     * @brief Launch WCET analysis for stall protection
     */
    static void analyzeStallProtection();

    /**
     * @brief Generate complete WCET certification package
     * @param output_dir Output directory for reports
     */
    static void generateCertificationPackage(const std::string& output_dir);
};

} // namespace ap