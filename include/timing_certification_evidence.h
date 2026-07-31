#ifndef TIMING_CERTIFICATION_EVIDENCE_H
#define TIMING_CERTIFICATION_EVIDENCE_H

#include "ap_types.h"
#include "certification.h"
#include <chrono>
#include <vector>
#include <map>
#include <string>
#include <memory>
#include <thread>
#include <atomic>
#include <mutex>

namespace ap {

/**
 * @brief Timing requirement types for DO-178C
 */
enum class TimingRequirementType {
    WCET,                    // Worst-Case Execution Time
    RESPONSE_TIME,           // End-to-end response time
    DEADLINE,                // Task deadline
    PERIOD,                  // Task period
    JITTER,                  // Timing jitter
    LATENCY,                 // Communication latency
    SYNCHRONIZATION,         // Synchronization accuracy
    FAILOVER_TIME           // Failover completion time
};

/**
 * @brief Timing measurement data
 */
struct TimingMeasurement {
    std::string task_name;
    TimingRequirementType requirement_type;
    Milliseconds measured_value;
    Milliseconds required_value;
    Milliseconds margin;
    bool requirement_met;
    std::chrono::steady_clock::time_point timestamp;
    std::string test_conditions;
    double confidence_level;
};

/**
 * @brief Statistical timing analysis results
 */
struct TimingStatistics {
    std::string task_name;
    Milliseconds min_time;
    Milliseconds max_time;
    Milliseconds mean_time;
    Milliseconds std_deviation;
    Milliseconds percentile_95;
    Milliseconds percentile_99;
    Milliseconds percentile_999;
    uint64_t sample_count;
    double coefficient_of_variation;
};

/**
 * @brief Timing constraint specification
 */
struct TimingConstraint {
    std::string constraint_id;
    std::string description;
    TimingRequirementType type;
    Milliseconds limit_value;
    std::string rationale;
    std::string traced_requirement;
    CertificationLevel dal_level;
};

/**
 * @brief Timing analysis method
 */
enum class TimingAnalysisMethod {
    MEASUREMENT_BASED,       // Direct measurement
    STATIC_ANALYSIS,        // Static code analysis
    HYBRID,                 // Combination of measurement and analysis
    PROBABILISTIC,          // Statistical analysis
    MODEL_BASED            // Model-based prediction
};

/**
 * @brief Timing test scenario
 */
struct TimingTestScenario {
    std::string scenario_id;
    std::string description;
    std::vector<std::string> active_tasks;
    double cpu_load_percent;
    double memory_usage_percent;
    std::string interference_pattern;
    bool worst_case_conditions;
};

/**
 * @brief Timing certification report
 */
struct TimingCertificationReport {
    std::string report_id;
    std::chrono::system_clock::time_point generation_time;
    std::string software_version;
    std::string hardware_platform;
    std::vector<TimingConstraint> constraints;
    std::vector<TimingMeasurement> measurements;
    std::vector<TimingStatistics> statistics;
    std::map<std::string, bool> compliance_summary;
    std::vector<std::string> deviations;
    std::string certification_statement;
};

/**
 * @brief Timing Certification Evidence Generator
 * 
 * Generates formal timing evidence for DO-178C certification,
 * including WCET analysis, response time analysis, and
 * timing constraint verification.
 * 
 * DAL: A (catastrophic failure condition)
 */
class TimingCertificationEvidence {
public:
    /**
     * @brief Constructor
     * @param dal_level Certification level (DAL A-E)
     */
    explicit TimingCertificationEvidence(CertificationLevel dal_level);
    
    ~TimingCertificationEvidence() = default;
    
    /**
     * @brief Register timing constraint
     * @param constraint Timing constraint specification
     * @return Status code
     */
    StatusCode registerConstraint(const TimingConstraint& constraint);
    
    /**
     * @brief Record timing measurement
     * @param measurement Timing measurement data
     * @return Status code
     */
    StatusCode recordMeasurement(const TimingMeasurement& measurement);
    
    /**
     * @brief Add timing statistics
     * @param statistics Timing statistics data
     * @return Status code
     */
    StatusCode addStatistics(const TimingStatistics& statistics);
    
    /**
     * @brief Set analysis method
     * @param method Timing analysis method
     */
    void setAnalysisMethod(TimingAnalysisMethod method);
    
    /**
     * @brief Add test scenario
     * @param scenario Timing test scenario
     * @return Status code
     */
    StatusCode addTestScenario(const TimingTestScenario& scenario);
    
    /**
     * @brief Perform WCET analysis
     * @param task_name Task name
     * @return WCET analysis result
     */
    TimingStatistics performWCETAnalysis(const std::string& task_name);
    
    /**
     * @brief Perform response time analysis
     * @param chain_name Response chain name
     * @return Response time analysis result
     */
    TimingStatistics performResponseTimeAnalysis(const std::string& chain_name);
    
    /**
     * @brief Verify timing constraints
     * @return true if all constraints are met
     */
    bool verifyAllConstraints();
    
    /**
     * @brief Generate certification report
     * @return Timing certification report
     */
    TimingCertificationReport generateReport();
    
    /**
     * @brief Export report to file
     * @param filename Output filename
     * @param format Output format ("PDF", "XML", "JSON")
     * @return Status code
     */
    StatusCode exportReport(const std::string& filename, 
                          const std::string& format = "PDF");
    
    /**
     * @brief Get constraint compliance status
     * @param constraint_id Constraint ID
     * @return true if constraint is met
     */
    bool isConstraintMet(const std::string& constraint_id) const;
    
    /**
     * @brief Get timing margin
     * @param task_name Task name
     * @param requirement_type Requirement type
     * @return Timing margin as percentage
     */
    double getTimingMargin(const std::string& task_name,
                         TimingRequirementType requirement_type) const;
    
    /**
     * @brief Add interference analysis
     * @param task_name Task name
     * @param interference_factor Interference factor (0.0-1.0)
     * @return Status code
     */
    StatusCode addInterferenceAnalysis(const std::string& task_name,
                                     double interference_factor);
    
    /**
     * @brief Validate evidence completeness
     * @return true if evidence is complete for certification
     */
    bool validateCompleteness() const;
    
    /**
     * @brief Get missing evidence items
     * @return List of missing evidence items
     */
    std::vector<std::string> getMissingEvidence() const;

private:
    /**
     * @brief Analyze timing measurements statistically
     * @param task_name Task name
     * @return Statistical analysis results
     */
    TimingStatistics analyzeTimingData(const std::string& task_name);
    
    /**
     * @brief Check DO-178C timing objectives
     * @return Map of objective compliance
     */
    std::map<std::string, bool> checkDO178CObjectives() const;
    
    /**
     * @brief Generate PDF report
     * @param report Certification report
     * @param filename Output filename
     * @return Status code
     */
    StatusCode generatePDFReport(const TimingCertificationReport& report,
                               const std::string& filename);
    
    /**
     * @brief Generate XML report
     * @param report Certification report
     * @param filename Output filename
     * @return Status code
     */
    StatusCode generateXMLReport(const TimingCertificationReport& report,
                               const std::string& filename);
    
    /**
     * @brief Generate JSON report
     * @param report Certification report
     * @param filename Output filename
     * @return Status code
     */
    StatusCode generateJSONReport(const TimingCertificationReport& report,
                                const std::string& filename);
    
    /**
     * @brief Calculate confidence interval
     * @param measurements Timing measurements
     * @param confidence_level Confidence level (e.g., 0.95)
     * @return Confidence interval bounds
     */
    std::pair<Milliseconds, Milliseconds> calculateConfidenceInterval(
        const std::vector<TimingMeasurement>& measurements,
        double confidence_level);
    
    /**
     * @brief Perform extreme value analysis
     * @param measurements Timing measurements
     * @return Extreme value prediction
     */
    Milliseconds performExtremeValueAnalysis(
        const std::vector<TimingMeasurement>& measurements);

    // Certification level
    CertificationLevel dal_level_;
    
    // Timing constraints
    std::vector<TimingConstraint> constraints_;
    
    // Timing measurements
    std::map<std::string, std::vector<TimingMeasurement>> measurements_;
    
    // Timing statistics
    std::map<std::string, TimingStatistics> statistics_;
    
    // Test scenarios
    std::vector<TimingTestScenario> test_scenarios_;
    
    // Analysis method
    TimingAnalysisMethod analysis_method_;
    
    // Interference factors
    std::map<std::string, double> interference_factors_;
    
    // Certification metadata
    std::string software_version_;
    std::string hardware_platform_;
    
    // Report generation
    uint32_t report_counter_;
    
    // Synchronization
    mutable std::mutex mutex_;
};

/**
 * @brief Real-time timing monitor
 * 
 * Monitors timing behavior in real-time and collects
 * evidence for certification.
 * 
 * DAL: A (catastrophic failure condition)
 */
class RealTimeTimingMonitor {
public:
    /**
     * @brief Constructor
     * @param evidence Timing certification evidence collector
     */
    explicit RealTimeTimingMonitor(
        std::shared_ptr<TimingCertificationEvidence> evidence);
    
    ~RealTimeTimingMonitor();
    
    /**
     * @brief Start monitoring
     * @return Status code
     */
    StatusCode startMonitoring();
    
    /**
     * @brief Stop monitoring
     * @return Status code
     */
    StatusCode stopMonitoring();
    
    /**
     * @brief Record task start
     * @param task_name Task name
     * @param timestamp Start timestamp
     */
    void recordTaskStart(const std::string& task_name,
                        const std::chrono::steady_clock::time_point& timestamp);
    
    /**
     * @brief Record task end
     * @param task_name Task name
     * @param timestamp End timestamp
     */
    void recordTaskEnd(const std::string& task_name,
                      const std::chrono::steady_clock::time_point& timestamp);
    
    /**
     * @brief Record event
     * @param event_name Event name
     * @param timestamp Event timestamp
     */
    void recordEvent(const std::string& event_name,
                    const std::chrono::steady_clock::time_point& timestamp);
    
    /**
     * @brief Get current timing violations
     * @return List of timing violations
     */
    std::vector<std::string> getTimingViolations() const;
    
    /**
     * @brief Check if monitoring is active
     * @return true if monitoring is active
     */
    bool isMonitoring() const { return monitoring_active_; }

private:
    /**
     * @brief Monitoring thread function
     */
    void monitoringThreadFunction();
    
    /**
     * @brief Check for timing violations
     */
    void checkTimingViolations();
    
    /**
     * @brief Update timing statistics
     */
    void updateStatistics();

    // Evidence collector
    std::shared_ptr<TimingCertificationEvidence> evidence_;
    
    // Task timing tracking
    std::map<std::string, std::chrono::steady_clock::time_point> task_start_times_;
    std::map<std::string, std::vector<Milliseconds>> task_durations_;
    
    // Event tracking
    std::map<std::string, std::chrono::steady_clock::time_point> event_times_;
    
    // Monitoring state
    std::atomic<bool> monitoring_active_;
    std::unique_ptr<std::thread> monitor_thread_;
    
    // Timing violations
    std::vector<std::string> violations_;
    
    // Synchronization
    mutable std::mutex mutex_;
};

} // namespace ap

// Requirement traceability for DO-178C compliance
AP_REQUIREMENT_TRACE("FCC-1.4.1", "Formal Timing Certification Evidence");
AP_REQUIREMENT_TRACE("FCC-1.4.2", "WCET Analysis");
AP_REQUIREMENT_TRACE("FCC-1.4.3", "Response Time Analysis");
AP_REQUIREMENT_TRACE("FCC-1.4.4", "Timing Constraint Verification");
AP_REQUIREMENT_TRACE("FCC-1.4.5", "DO-178C Timing Objectives");

#endif // TIMING_CERTIFICATION_EVIDENCE_H