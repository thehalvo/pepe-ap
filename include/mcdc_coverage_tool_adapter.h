#ifndef MCDC_COVERAGE_TOOL_ADAPTER_H
#define MCDC_COVERAGE_TOOL_ADAPTER_H

#include "ap_types.h"
#include "fcc_mcdc_coverage_reporter.h"
#include <string>
#include <vector>
#include <map>
#include <memory>

namespace ap {

/**
 * @brief Coverage data from instrumentation
 */
struct InstrumentationData {
    std::string source_file;
    size_t line_number;
    std::string function_name;
    std::string condition_expression;
    std::vector<bool> condition_values;
    bool decision_outcome;
    uint64_t execution_count;
    TimePoint timestamp;
};

/**
 * @brief Coverage tool configuration
 */
struct CoverageToolConfig {
    enum class ToolType {
        GCOV,           // GNU gcov
        LLVM_COV,       // LLVM coverage
        VECTORCAST,     // VectorCAST for DO-178C
        LDRA,           // LDRA tool suite
        CANTATA,        // Cantata++ for aviation
        CUSTOM          // Custom instrumentation
    };
    
    ToolType tool_type;
    std::string tool_path;
    std::string data_directory;
    std::string build_directory;
    std::vector<std::string> source_filters;
    bool real_time_collection = false;
    bool binary_format = true;
};

/**
 * @brief MC/DC Coverage Tool Adapter
 * 
 * Integrates with actual code coverage tools to collect MC/DC data
 * for DO-178C certification. Supports various coverage tools used
 * in aviation software development.
 * 
 * DAL: A (certification-critical tooling)
 */
class MCDCCoverageToolAdapter {
public:
    MCDCCoverageToolAdapter();
    virtual ~MCDCCoverageToolAdapter() = default;

    /**
     * @brief Initialize the coverage tool adapter
     * @param config Tool configuration
     * @return Status code
     */
    StatusCode initialize(const CoverageToolConfig& config);

    /**
     * @brief Start coverage data collection
     * @param test_id Test execution identifier
     * @return Status code
     */
    StatusCode startCollection(const std::string& test_id);

    /**
     * @brief Stop coverage data collection
     * @return Status code
     */
    StatusCode stopCollection();

    /**
     * @brief Parse coverage data from tool output
     * @param coverage_files List of coverage data files
     * @return Status code
     */
    StatusCode parseCoverageData(const std::vector<std::string>& coverage_files);

    /**
     * @brief Import parsed data into MC/DC reporter
     * @param reporter Target MC/DC reporter
     * @return Number of coverage points imported
     */
    size_t importToReporter(FCCMCDCCoverageReporter& reporter);

    /**
     * @brief Get instrumentation points for a file
     * @param source_file Source file path
     * @return Vector of instrumentation data
     */
    std::vector<InstrumentationData> getInstrumentationData(
        const std::string& source_file) const;

    /**
     * @brief Generate instrumentation macros for source code
     * @param output_file Header file for macros
     * @return true if generated successfully
     */
    bool generateInstrumentationMacros(const std::string& output_file);

    /**
     * @brief Validate tool qualification for DO-178C
     * @return Qualification status
     */
    bool validateToolQualification() const;

    /**
     * @brief Get tool qualification data
     * @return Qualification information
     */
    std::map<std::string, std::string> getToolQualificationData() const;

    /**
     * @brief Export coverage in DO-178C format
     * @param export_path Export directory
     * @return Status code
     */
    StatusCode exportDO178CFormat(const std::string& export_path);

protected:
    /**
     * @brief Parse GCOV format data
     */
    virtual StatusCode parseGCOVData(const std::string& gcda_file);

    /**
     * @brief Parse LLVM coverage format
     */
    virtual StatusCode parseLLVMCovData(const std::string& profdata_file);

    /**
     * @brief Parse VectorCAST format
     */
    virtual StatusCode parseVectorCASTData(const std::string& vcast_file);

    /**
     * @brief Parse LDRA format
     */
    virtual StatusCode parseLDRAData(const std::string& ldra_file);

    /**
     * @brief Parse Cantata format
     */
    virtual StatusCode parseCantataData(const std::string& cantata_file);

    /**
     * @brief Extract decision/condition info from expression
     */
    MCDCCoveragePoint extractCoveragePoint(
        const std::string& file,
        size_t line,
        const std::string& expression);

    /**
     * @brief Map tool-specific data to MC/DC format
     */
    InstrumentationData mapToInstrumentationData(
        const void* tool_specific_data);

private:
    CoverageToolConfig config_;
    std::string current_test_id_;
    bool collection_active_ = false;
    
    // Parsed instrumentation data
    std::map<std::string, std::vector<InstrumentationData>> instrumentation_data_;
    
    // Tool-specific handlers
    std::unique_ptr<void, void(*)(void*)> tool_handle_;
    
    // Coverage point registry
    std::map<std::string, MCDCCoveragePoint> coverage_points_;
    
    // Statistics
    size_t total_decisions_found_ = 0;
    size_t total_conditions_found_ = 0;
    size_t total_test_vectors_ = 0;
};

/**
 * @brief Real-time coverage collector for HIL/SIL testing
 */
class RealTimeCoverageCollector : public MCDCCoverageToolAdapter {
public:
    /**
     * @brief Hook for runtime coverage collection
     */
    static void coverageHook(
        const char* file,
        int line,
        const char* expression,
        const bool* conditions,
        size_t num_conditions,
        bool outcome);

    /**
     * @brief Enable real-time collection
     */
    StatusCode enableRealTimeCollection();

    /**
     * @brief Disable real-time collection
     */
    StatusCode disableRealTimeCollection();

    /**
     * @brief Flush collected data
     */
    StatusCode flushCollectedData();

private:
    static RealTimeCoverageCollector* instance_;
    std::mutex collection_mutex_;
    std::vector<InstrumentationData> real_time_buffer_;
};

} // namespace ap

#endif // MCDC_COVERAGE_TOOL_ADAPTER_H