#ifndef FORMAL_TIMING_VERIFICATION_REPORTER_H
#define FORMAL_TIMING_VERIFICATION_REPORTER_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include "formal_wcet_analysis.h"
#include "wcet_analysis_tools.h"
#include "certification.h"
#include "requirements_traceability_matrix.h"

namespace ap {

/**
 * @brief Timing requirement specification
 */
struct TimingRequirement {
    std::string requirement_id;
    std::string description;
    std::string function_scope;  // Function or component name
    double bound_ms;             // Time bound in milliseconds
    std::string requirement_type; // execution_time, response_time, deadline, etc.
    DesignAssuranceLevel dal_level;
    bool is_hard_realtime;
    std::string source_document;
    std::vector<std::string> verification_methods;
};

/**
 * @brief Timing verification result
 */
struct TimingVerificationResult {
    std::string requirement_id;
    std::string function_name;
    double measured_wcet_ms;
    double analytical_wcet_ms;
    double requirement_bound_ms;
    bool meets_requirement;
    double margin_percent;
    std::string verification_method;
    std::chrono::system_clock::time_point verification_date;
    std::string evidence_reference;
    std::vector<std::string> assumptions;
};

/**
 * @brief Timing analysis configuration
 */
struct TimingAnalysisConfig {
    std::string hardware_platform;
    std::string processor_model;
    double clock_frequency_mhz;
    std::string cache_configuration;
    std::string memory_configuration;
    std::string rtos_name;
    std::string rtos_version;
    std::map<std::string, std::string> compiler_options;
    bool cache_analysis_enabled;
    bool pipeline_analysis_enabled;
    bool interrupt_analysis_enabled;
};

/**
 * @brief Timing anomaly detected during analysis
 */
struct TimingAnomaly {
    std::string anomaly_id;
    std::string function_name;
    std::string anomaly_type;  // cache_anomaly, pipeline_anomaly, etc.
    std::string description;
    double impact_ms;
    std::string mitigation;
    bool affects_wcet;
};

/**
 * @brief Timing verification summary
 */
struct TimingVerificationSummary {
    size_t total_requirements;
    size_t verified_requirements;
    size_t passed_requirements;
    size_t failed_requirements;
    double verification_coverage_percent;
    
    // Per-component summary
    std::map<std::string, size_t> requirements_by_component;
    std::map<std::string, size_t> passed_by_component;
    std::map<std::string, double> wcet_by_component;
    
    // Critical paths
    std::vector<std::string> critical_functions;
    std::vector<std::string> marginal_functions;  // Close to limit
    
    // Overall metrics
    double total_system_wcet_ms;
    double worst_case_response_time_ms;
    double average_margin_percent;
    size_t timing_anomalies_found;
};

/**
 * @brief Formal Timing Verification Reporter
 * 
 * Generates comprehensive timing verification reports for DO-178C certification,
 * including WCET analysis results, timing requirement verification, and formal proofs.
 */
class FormalTimingVerificationReporter {
public:
    FormalTimingVerificationReporter();
    ~FormalTimingVerificationReporter();
    
    /**
     * @brief Initialize reporter with project configuration
     * @param project_name Project name
     * @param analysis_config Timing analysis configuration
     * @return Status code
     */
    StatusCode initialize(const std::string& project_name,
                         const TimingAnalysisConfig& analysis_config);
    
    /**
     * @brief Register timing requirement
     * @param requirement Timing requirement
     * @return Status code
     */
    StatusCode registerRequirement(const TimingRequirement& requirement);
    
    /**
     * @brief Record verification result
     * @param result Verification result
     * @return Status code
     */
    StatusCode recordVerificationResult(const TimingVerificationResult& result);
    
    /**
     * @brief Record timing anomaly
     * @param anomaly Timing anomaly
     * @return Status code
     */
    StatusCode recordTimingAnomaly(const TimingAnomaly& anomaly);
    
    /**
     * @brief Import timing requirements from specification
     * @param spec_file Specification file path
     * @return Number of requirements imported
     */
    size_t importRequirementsFromSpec(const std::string& spec_file);
    
    /**
     * @brief Import WCET analysis results
     * @param wcet_analyzer WCET analyzer instance
     * @return Status code
     */
    StatusCode importWCETResults(std::shared_ptr<FormalWCETAnalysis> wcet_analyzer);
    
    /**
     * @brief Calculate verification summary
     * @return Timing verification summary
     */
    TimingVerificationSummary calculateVerificationSummary() const;
    
    /**
     * @brief Generate formal timing verification report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateTimingVerificationReport(const std::string& output_file);
    
    /**
     * @brief Generate WCET analysis report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateWCETAnalysisReport(const std::string& output_file);
    
    /**
     * @brief Generate timing requirements compliance matrix
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateComplianceMatrix(const std::string& output_file);
    
    /**
     * @brief Generate timing anomaly report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateAnomalyReport(const std::string& output_file);
    
    /**
     * @brief Generate certification evidence package
     * @param output_directory Output directory
     * @return true if successful
     */
    bool generateCertificationEvidence(const std::string& output_directory);
    
    /**
     * @brief Generate timing budget allocation report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateTimingBudgetReport(const std::string& output_file);
    
    /**
     * @brief Check if all timing requirements are met
     * @return true if all requirements met
     */
    bool areAllRequirementsMet() const;
    
    /**
     * @brief Get failed timing requirements
     * @return Vector of failed requirement IDs
     */
    std::vector<std::string> getFailedRequirements() const;
    
    /**
     * @brief Get timing margin for requirement
     * @param requirement_id Requirement ID
     * @return Timing margin in percent
     */
    double getTimingMargin(const std::string& requirement_id) const;
    
    /**
     * @brief Integration with other tools
     */
    void integrateWithRTM(std::shared_ptr<certification::RequirementsTraceabilityMatrix> rtm);
    void integrateWithWCETAnalyzer(std::shared_ptr<FormalWCETAnalysis> wcet_analyzer);
    
    /**
     * @brief Export timing data
     * @param export_file Export file path
     * @param format Export format (JSON, XML, CSV)
     * @return Status code
     */
    StatusCode exportTimingData(const std::string& export_file,
                               const std::string& format = "JSON");

private:
    // Configuration
    std::string project_name_;
    TimingAnalysisConfig analysis_config_;
    std::chrono::system_clock::time_point analysis_date_;
    
    // Timing data
    std::map<std::string, TimingRequirement> requirements_;
    std::vector<TimingVerificationResult> verification_results_;
    std::vector<TimingAnomaly> timing_anomalies_;
    std::map<std::string, std::vector<std::string>> function_to_requirements_;
    
    // External integrations
    std::shared_ptr<certification::RequirementsTraceabilityMatrix> rtm_;
    std::shared_ptr<FormalWCETAnalysis> wcet_analyzer_;
    
    // Helper methods
    std::string generateHTMLHeader(const std::string& title) const;
    std::string formatTimingValue(double time_ms) const;
    std::string formatVerificationMethod(const std::string& method) const;
    std::string generateTimingDiagram(const std::vector<TimingVerificationResult>& results) const;
    
    // Analysis helpers
    std::vector<TimingVerificationResult> getResultsForFunction(const std::string& function) const;
    std::vector<TimingRequirement> getRequirementsForComponent(const std::string& component) const;
    double calculateWorstCasePath(const std::vector<std::string>& functions) const;
    
    // Report generation helpers
    void generateExecutiveSummary(std::ofstream& file, const TimingVerificationSummary& summary) const;
    void generateDetailedResults(std::ofstream& file) const;
    void generateCriticalPathAnalysis(std::ofstream& file) const;
    void generateHardwareAssumptions(std::ofstream& file) const;
    void generateCertificationStatement(std::ofstream& file) const;
};

/**
 * @brief Timing report formatter utilities
 */
class TimingReportFormatter {
public:
    /**
     * @brief Create timing gantt chart
     * @param results Verification results
     * @param output_file Output file path
     * @return true if successful
     */
    static bool createTimingGanttChart(
        const std::vector<TimingVerificationResult>& results,
        const std::string& output_file);
    
    /**
     * @brief Generate timing histogram
     * @param results Verification results
     * @param output_file Output file path
     * @return true if successful
     */
    static bool generateTimingHistogram(
        const std::vector<TimingVerificationResult>& results,
        const std::string& output_file);
    
    /**
     * @brief Create DO-178C timing evidence table
     * @param reporter Timing reporter instance
     * @param output_file Output file path
     * @return true if successful
     */
    static bool createDO178CTimingEvidence(
        const FormalTimingVerificationReporter& reporter,
        const std::string& output_file);
    
    /**
     * @brief Generate schedulability analysis report
     * @param requirements Timing requirements
     * @param results Verification results
     * @param output_file Output file path
     * @return true if successful
     */
    static bool generateSchedulabilityReport(
        const std::map<std::string, TimingRequirement>& requirements,
        const std::vector<TimingVerificationResult>& results,
        const std::string& output_file);
};

/**
 * @brief Autopilot timing requirements definitions
 */
class AutopilotTimingRequirements {
public:
    /**
     * @brief Get standard FCC timing requirements
     * @return Vector of timing requirements
     */
    static std::vector<TimingRequirement> getFCCTimingRequirements();
    
    /**
     * @brief Get sensor fusion timing requirements
     * @return Vector of timing requirements
     */
    static std::vector<TimingRequirement> getSensorFusionRequirements();
    
    /**
     * @brief Get flight envelope protection timing requirements
     * @return Vector of timing requirements
     */
    static std::vector<TimingRequirement> getFEPTimingRequirements();
    
    /**
     * @brief Get stall protection timing requirements
     * @return Vector of timing requirements
     */
    static std::vector<TimingRequirement> getStallProtectionRequirements();
    
    /**
     * @brief Get all autopilot timing requirements
     * @param dal_level DAL level
     * @return Vector of all timing requirements
     */
    static std::vector<TimingRequirement> getAllRequirements(DesignAssuranceLevel dal_level);
};

} // namespace ap

#endif // FORMAL_TIMING_VERIFICATION_REPORTER_H