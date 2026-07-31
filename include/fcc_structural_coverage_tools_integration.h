#ifndef FCC_STRUCTURAL_COVERAGE_TOOLS_INTEGRATION_H
#define FCC_STRUCTURAL_COVERAGE_TOOLS_INTEGRATION_H

/**
 * @file fcc_structural_coverage_tools_integration.h
 * @brief Structural Coverage Tools Integration for Flight Control Computer
 *
 * DO-178C DAL A/B Verification Evidence:
 * - [VR-FCC-02]: Structural coverage analysis shall meet DO-178C DAL A/B guidelines
 *                with no missed or partial paths for flight-critical logic
 * - [CR-SW-01]: All DAL A software modules shall achieve MC/DC structural coverage
 * - [CR-SW-02]: All DAL B software modules shall achieve Decision Coverage with MC/DC recommended
 * - [CR-DEL-02]: Structural Coverage Analysis Report ensuring DO-178C objectives are met
 *
 * This module provides integration with industry-standard structural coverage
 * analysis tools (gcov, LCOV, BullseyeCoverage, VectorCAST, LDRA) to support
 * DO-178C certification requirements for DAL A/B flight-critical software.
 */

#include <memory>
#include <vector>
#include <string>
#include <map>
#include <set>
#include <functional>
#include <chrono>
#include <mutex>

#include "ap_types.h"
#include "certification.h"
#include "structural_coverage_analyzer.h"
#include "mcdc_coverage_tool_adapter.h"
#include "flight_control_computer.h"

namespace ap {
namespace fcc {
namespace coverage {

/**
 * @brief Supported coverage analysis tools
 */
enum class CoverageToolType {
    GCOV,           // GNU Coverage
    LCOV,           // Linux Coverage
    BULLSEYE,       // BullseyeCoverage
    VECTORCAST,     // VectorCAST
    LDRA,           // LDRA Testbed
    CANTATA,        // Cantata++
    TESSY,          // Tessy
    CUSTOM          // Custom instrumentation
};

/**
 * @brief Coverage instrumentation point
 */
struct InstrumentationPoint {
    std::string id;
    std::string file_path;
    size_t line_number;
    std::string function_name;
    std::string point_type;  // statement, decision, condition, mcdc_pair
    bool is_covered = false;
    size_t hit_count = 0;
    std::vector<bool> condition_values;  // For MC/DC tracking
    TimePoint last_hit_time;
};

/**
 * @brief Coverage tool configuration
 */
struct CoverageToolConfig {
    CoverageToolType tool_type = CoverageToolType::GCOV;
    std::string tool_executable_path;
    std::string coverage_data_directory;
    std::string source_root_directory;

    // Tool-specific options
    std::map<std::string, std::string> tool_options;

    // Coverage requirements
    ap::certification::DesignAssuranceLevel target_dal =
        ap::certification::DesignAssuranceLevel::DAL_A;
    double required_statement_coverage = 100.0;
    double required_decision_coverage = 100.0;
    double required_mcdc_coverage = 100.0;

    // Instrumentation options
    bool enable_runtime_instrumentation = true;
    bool enable_function_coverage = true;
    bool enable_branch_coverage = true;
    bool enable_condition_coverage = true;
    bool enable_mcdc_coverage = true;

    // Analysis options
    bool generate_html_reports = true;
    bool generate_xml_reports = true;
    bool generate_certification_reports = true;
    std::string report_output_directory = "coverage_reports";
};

/**
 * @brief Real-time coverage data
 */
struct RealTimeCoverageData {
    std::chrono::steady_clock::time_point timestamp;
    double statement_coverage_percent;
    double decision_coverage_percent;
    double mcdc_coverage_percent;
    size_t total_instrumentation_points;
    size_t covered_instrumentation_points;
    std::map<std::string, double> coverage_by_module;
};

/**
 * @brief Coverage analysis session
 */
struct CoverageSession {
    std::string session_id;
    std::chrono::system_clock::time_point start_time;
    std::chrono::system_clock::time_point end_time;
    std::string test_scenario_name;
    std::vector<InstrumentationPoint> instrumentation_data;
    ap::certification::StructuralCoverageMetrics final_metrics;
    bool session_complete = false;
};

/**
 * @brief FCC Structural Coverage Tools Integration
 *
 * Provides integration with various structural coverage analysis tools
 * to support DO-178C certification requirements for Flight Control
 * Computer software.
 *
 * @requirement [VR-FCC-02] Structural coverage analysis shall meet DO-178C DAL A/B
 *              guidelines with no missed or partial paths for flight-critical logic
 * @requirement [DR-FCC-02] Software shall achieve MC/DC for DAL A allocation
 *
 * DAL: A (certification-critical tooling)
 */
class FCCStructuralCoverageToolsIntegration {
public:
    FCCStructuralCoverageToolsIntegration();
    ~FCCStructuralCoverageToolsIntegration();

    /**
     * @brief Initialize coverage tools integration
     * @param config Coverage tool configuration
     * @return Status code
     */
    StatusCode initialize(const CoverageToolConfig& config);

    /**
     * @brief Register FCC module for coverage tracking
     * @param fcc FCC instance
     * @param module_name Module identifier
     */
    void registerFCCModule(
        std::shared_ptr<FlightControlComputer> fcc,
        const std::string& module_name);

    /**
     * @brief Configure specific coverage tool
     * @param tool_type Type of coverage tool
     * @param options Tool-specific options
     * @return Status code
     */
    StatusCode configureTool(
        CoverageToolType tool_type,
        const std::map<std::string, std::string>& options);

    /**
     * @brief Start coverage data collection
     * @param session_name Name for this coverage session
     * @return Session ID
     */
    std::string startCoverageSession(const std::string& session_name);

    /**
     * @brief Stop coverage data collection
     * @param session_id Session to stop
     * @return Final coverage metrics
     */
    ap::certification::StructuralCoverageMetrics stopCoverageSession(
        const std::string& session_id);

    /**
     * @brief Import coverage data from tool
     * @param tool_type Source tool type
     * @param data_file Path to coverage data
     * @return Status code
     */
    StatusCode importCoverageData(
        CoverageToolType tool_type,
        const std::string& data_file);

    /**
     * @brief Export coverage data to tool format
     * @param tool_type Target tool type
     * @param output_file Output file path
     * @return Status code
     */
    StatusCode exportCoverageData(
        CoverageToolType tool_type,
        const std::string& output_file);

    /**
     * @brief Get real-time coverage data
     * @return Current coverage data
     */
    RealTimeCoverageData getRealTimeCoverage() const;

    /**
     * @brief Analyze coverage for specific function
     * @param function_name Function to analyze
     * @return Coverage metrics for function
     */
    ap::certification::StructuralCoverageMetrics analyzeFunctionCoverage(
        const std::string& function_name) const;

    /**
     * @brief Find uncovered code paths
     * @param coverage_type Type of coverage to check
     * @return List of uncovered paths
     */
    std::vector<InstrumentationPoint> findUncoveredPaths(
        const std::string& coverage_type = "all") const;

    /**
     * @brief Generate MC/DC truth table
     * @param function_name Function to analyze
     * @param output_file Output file for truth table
     * @return true if successful
     */
    bool generateMCDCTruthTable(
        const std::string& function_name,
        const std::string& output_file);

    /**
     * @brief Verify coverage meets DO-178C requirements
     * @param dal Target DAL level
     * @return Verification report
     */
    std::string verifyDO178CCompliance(
        ap::certification::DesignAssuranceLevel dal) const;

    /**
     * @brief Generate comprehensive coverage report
     * @param session_id Coverage session
     * @param output_directory Output directory
     * @return true if successful
     */
    bool generateCoverageReport(
        const std::string& session_id,
        const std::string& output_directory);

    /**
     * @brief Instrument source code for coverage
     * @param source_files Files to instrument
     * @param output_directory Instrumented output
     * @return Number of instrumentation points
     */
    size_t instrumentSourceCode(
        const std::vector<std::string>& source_files,
        const std::string& output_directory);

    /**
     * @brief Merge coverage data from multiple runs
     * @param session_ids Sessions to merge
     * @param output_session_name Merged session name
     * @return Merged session ID
     */
    std::string mergeCoverageSessions(
        const std::vector<std::string>& session_ids,
        const std::string& output_session_name);

    /**
     * @brief Compare coverage between versions
     * @param baseline_session Baseline session ID
     * @param current_session Current session ID
     * @return Comparison report
     */
    std::string compareCoverage(
        const std::string& baseline_session,
        const std::string& current_session) const;

    /**
     * @brief Get coverage trend over time
     * @param module_name Module to analyze
     * @param time_period Time period in days
     * @return Coverage trend data
     */
    std::vector<RealTimeCoverageData> getCoverageTrend(
        const std::string& module_name,
        int time_period_days) const;

    /**
     * @brief Generate test case recommendations
     * @param uncovered_points Uncovered instrumentation points
     * @return Test case recommendations
     */
    std::vector<std::string> generateTestRecommendations(
        const std::vector<InstrumentationPoint>& uncovered_points) const;

    /**
     * @brief Set custom instrumentation callback
     * @param callback Function called on each instrumentation hit
     */
    void setInstrumentationCallback(
        std::function<void(const InstrumentationPoint&)> callback);

    /**
     * @brief Enable/disable real-time coverage monitoring
     * @param enable Enable flag
     */
    void enableRealTimeMonitoring(bool enable);

    /**
     * @brief Get active coverage sessions
     * @return List of active session IDs
     */
    std::vector<std::string> getActiveSessions() const;

    /**
     * @brief Archive completed coverage session
     * @param session_id Session to archive
     * @param archive_path Archive location
     * @return true if successful
     */
    bool archiveSession(
        const std::string& session_id,
        const std::string& archive_path);

private:
    // Configuration
    CoverageToolConfig config_;

    // Coverage analyzer
    std::shared_ptr<ap::certification::StructuralCoverageAnalyzer> coverage_analyzer_;

    // Tool adapters
    std::map<CoverageToolType, std::shared_ptr<void>> tool_adapters_;

    // Registered FCC modules
    std::map<std::string, std::shared_ptr<FlightControlComputer>> fcc_modules_;

    // Coverage sessions
    std::map<std::string, CoverageSession> coverage_sessions_;
    std::set<std::string> active_sessions_;

    // Instrumentation data
    std::map<std::string, InstrumentationPoint> instrumentation_points_;
    mutable std::mutex instrumentation_mutex_;

    // Real-time monitoring
    std::atomic<bool> monitoring_enabled_;
    std::thread monitoring_thread_;
    RealTimeCoverageData current_coverage_data_;
    mutable std::mutex coverage_data_mutex_;

    // Callbacks
    std::function<void(const InstrumentationPoint&)> instrumentation_callback_;

    // Tool-specific methods
    StatusCode initializeGCov();
    StatusCode initializeLCov();
    StatusCode initializeBullseye();
    StatusCode initializeVectorCAST();
    StatusCode initializeLDRA();
    StatusCode initializeCustom();

    // Coverage data processing
    void processGCovData(const std::string& data_file);
    void processLCovData(const std::string& data_file);
    void processBullseyeData(const std::string& data_file);
    void processVectorCASTData(const std::string& data_file);
    void parseGCovFile(const std::string& gcov_file);

    // MC/DC analysis helpers
    bool evaluateDecision(
        const std::vector<InstrumentationPoint>& conditions,
        size_t combination) const;
    std::string findIndependencePairs(
        const std::vector<InstrumentationPoint>& conditions,
        size_t combination) const;
    double calculateMCDCCoverage(
        const std::vector<InstrumentationPoint>& conditions) const;

    // Instrumentation
    void instrumentFunction(const std::string& function_name);
    void recordInstrumentationHit(const std::string& point_id);
    void updateCoverageMetrics();

    // Monitoring
    void monitoringLoop();
    void collectRealTimeCoverage();

    // Report generation
    void generateHTMLReport(
        const CoverageSession& session,
        const std::string& output_file);
    void generateXMLReport(
        const CoverageSession& session,
        const std::string& output_file);
    void generateCertificationReport(
        const CoverageSession& session,
        const std::string& output_file);

    // Utilities
    std::string generateSessionId() const;
    bool validateToolConfiguration(CoverageToolType tool_type) const;
    std::string getToolExecutable(CoverageToolType tool_type) const;
    std::vector<std::string> getSourceFiles(const std::string& module_name) const;
};

/**
 * @brief Factory for creating coverage tool configurations
 */
class CoverageToolConfigFactory {
public:
    static CoverageToolConfig createGCovConfig();
    static CoverageToolConfig createLCovConfig();
    static CoverageToolConfig createBullseyeConfig();
    static CoverageToolConfig createVectorCASTConfig();
    static CoverageToolConfig createLDRAConfig();
    static CoverageToolConfig createDO178CCompliantConfig();
};

/**
 * @brief Utilities for coverage analysis
 */
class CoverageAnalysisUtils {
public:
    /**
     * @brief Convert between coverage tool formats
     * @param input_file Input coverage data
     * @param input_format Input tool format
     * @param output_file Output file path
     * @param output_format Output tool format
     * @return true if successful
     */
    static bool convertCoverageFormat(
        const std::string& input_file,
        CoverageToolType input_format,
        const std::string& output_file,
        CoverageToolType output_format);

    /**
     * @brief Validate coverage data integrity
     * @param coverage_file Coverage data file
     * @param tool_type Tool that generated data
     * @return Validation errors (empty if valid)
     */
    static std::vector<std::string> validateCoverageData(
        const std::string& coverage_file,
        CoverageToolType tool_type);

    /**
     * @brief Generate coverage heatmap visualization
     * @param coverage_data Coverage metrics
     * @param source_file Source file to visualize
     * @param output_image Output image file
     * @return true if successful
     */
    static bool generateCoverageHeatmap(
        const ap::certification::StructuralCoverageMetrics& coverage_data,
        const std::string& source_file,
        const std::string& output_image);

    /**
     * @brief Calculate coverage delta between sessions
     * @param session1 First coverage session
     * @param session2 Second coverage session
     * @return Coverage delta metrics
     */
    static ap::certification::StructuralCoverageMetrics calculateCoverageDelta(
        const CoverageSession& session1,
        const CoverageSession& session2);
};

} // namespace coverage
} // namespace fcc
} // namespace ap

#endif // FCC_STRUCTURAL_COVERAGE_TOOLS_INTEGRATION_H