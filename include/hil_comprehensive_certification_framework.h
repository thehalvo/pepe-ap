#ifndef HIL_COMPREHENSIVE_CERTIFICATION_FRAMEWORK_H
#define HIL_COMPREHENSIVE_CERTIFICATION_FRAMEWORK_H

#include "hil_test_framework.h"
#include "real_time_fault_constraint_validation.h"
#include "formal_timing_verification_reporter.h"
#include "timing_requirements_verification.h"
#include "performance_metrics.h"
#include "certification_artifacts_complete.h"
#include <memory>
#include <vector>
#include <map>
#include <functional>

namespace ap {
namespace test {

/**
 * @brief Comprehensive HIL Certification Test Framework
 *
 * Integrates HIL testing with real-time constraint validation under fault conditions
 * and automated timing bound verification report generation per DO-178C DAL A/B requirements.
 */
class HILComprehensiveCertificationFramework {
public:
    /**
     * @brief Comprehensive test configuration combining HIL and certification requirements
     */
    struct ComprehensiveCertificationConfig {
        HILTestConfig hil_config;

        // Real-time constraint validation configuration
        bool enable_fault_constraint_validation = true;
        bool enable_automated_fault_injection = true;
        double fault_timing_degradation_tolerance = 0.2; // 20% degradation allowed under faults

        // Timing verification configuration
        bool generate_timing_verification_reports = true;
        bool generate_wcet_analysis_reports = true;
        bool generate_compliance_matrix = true;
        bool generate_certification_evidence_package = true;

        // Report output configuration
        std::string certification_output_directory = "certification_evidence";
        std::string report_prefix = "HIL_CERT";

        // DO-178C compliance levels
        bool validate_dal_a_requirements = true;
        bool validate_dal_b_requirements = true;
    };

    /**
     * @brief Comprehensive test results including timing validation and fault analysis
     */
    struct ComprehensiveTestResults {
        HILTestResults hil_results;

        // Real-time constraint validation results
        RealTimeFaultConstraintValidation::FaultTimingHealth fault_timing_health;
        std::vector<RealTimeFaultConstraintValidation::FaultTimingViolation> fault_violations;
        bool all_fault_constraints_met = false;

        // Timing verification results
        TimingVerificationSummary timing_summary;
        std::vector<TimingVerificationResult> timing_results;
        std::vector<TimingAnomaly> timing_anomalies;
        bool all_timing_requirements_met = false;

        // Overall certification status
        bool certification_ready = false;
        std::vector<std::string> certification_issues;

        // Detailed metrics per fault condition
        std::map<RealTimeFaultConstraintValidation::FaultCondition,
                 std::map<std::string, double>> fault_timing_metrics;
    };

    /**
     * @brief Certification test scenario with integrated fault injection and timing verification
     */
    struct CertificationTestScenario {
        HILTestScenario base_scenario;

        // Fault injection scenarios
        std::vector<RealTimeFaultConstraintValidation::FaultInjectionController::FaultInjectionScenario>
            fault_scenarios;

        // Timing requirements to verify
        std::vector<TimingRequirement> timing_requirements;

        // Expected degradation under faults
        std::map<RealTimeFaultConstraintValidation::FaultCondition, double> expected_degradation;

        // Certification objectives
        std::vector<std::string> do178c_objectives;
        DevelopmentAssuranceLevel dal_level = DevelopmentAssuranceLevel::A;
    };

public:
    HILComprehensiveCertificationFramework();
    ~HILComprehensiveCertificationFramework();

    /**
     * @brief Initialize the comprehensive certification framework
     */
    StatusCode initialize(const ComprehensiveCertificationConfig& config);

    /**
     * @brief Set HIL test framework instance
     */
    void setHILFramework(std::shared_ptr<HILTestFramework> hil_framework);

    /**
     * @brief Run comprehensive certification test scenario
     */
    ComprehensiveTestResults runCertificationScenario(const CertificationTestScenario& scenario);

    /**
     * @brief Run complete DO-178C certification test suite
     */
    ComprehensiveTestResults runDO178CCertificationSuite(DevelopmentAssuranceLevel dal_level);

    /**
     * @brief Specific certification test suites
     */
    ComprehensiveTestResults runFCCFaultToleranceTests();
    ComprehensiveTestResults runSensorFailureTimingTests();
    ComprehensiveTestResults runFEPFaultResponseTests();
    ComprehensiveTestResults runStallProtectionFaultTests();
    ComprehensiveTestResults runMultipleFaultTests();
    ComprehensiveTestResults runTimingBoundaryTests();
    ComprehensiveTestResults runCPUOverloadTests();
    ComprehensiveTestResults runMemoryConstraintTests();

    /**
     * @brief Generate comprehensive certification report package
     */
    StatusCode generateCertificationPackage(
        const ComprehensiveTestResults& results,
        const std::string& output_directory);

    /**
     * @brief Validate results against DO-178C requirements
     */
    bool validateDO178CCompliance(const ComprehensiveTestResults& results,
                                  DevelopmentAssuranceLevel dal_level);

    /**
     * @brief Get fault injection controller for custom scenarios
     */
    RealTimeFaultConstraintValidation::FaultInjectionController& getFaultInjectionController();

    /**
     * @brief Get timing verification reporter for custom reports
     */
    FormalTimingVerificationReporter& getTimingReporter();

    /**
     * @brief Real-time monitoring during test execution
     */
    void enableRealTimeMonitoring(bool enable);
    void setTimingViolationCallback(
        std::function<void(const RealTimeFaultConstraintValidation::FaultTimingViolation&)> callback);
    void setPerformanceViolationCallback(
        std::function<void(const std::string&, double, double)> callback);

private:
    // Configuration
    ComprehensiveCertificationConfig config_;

    // Core components
    std::shared_ptr<HILTestFramework> hil_framework_;
    std::unique_ptr<RealTimeFaultConstraintValidation> fault_validator_;
    std::unique_ptr<FormalTimingVerificationReporter> timing_reporter_;
    std::unique_ptr<TimingRequirementsVerification> timing_verifier_;
    std::unique_ptr<PerformanceMetricsManager> metrics_manager_;

    // Test execution state
    bool initialized_ = false;
    bool real_time_monitoring_enabled_ = false;
    std::atomic<bool> test_running_{false};

    // Callbacks
    std::function<void(const RealTimeFaultConstraintValidation::FaultTimingViolation&)>
        timing_violation_callback_;
    std::function<void(const std::string&, double, double)> performance_violation_callback_;

    // Internal methods
    void setupFaultTimingRequirements();
    void injectFaultScenarios(const std::vector<RealTimeFaultConstraintValidation::
                             FaultInjectionController::FaultInjectionScenario>& scenarios);
    void collectTimingMeasurements(HILTestResults& hil_results);
    void validateFaultTimingConstraints(ComprehensiveTestResults& results);
    void generateDetailedReports(const ComprehensiveTestResults& results,
                               const std::string& output_directory);

    // Test scenario builders
    CertificationTestScenario buildFCCFaultScenario();
    CertificationTestScenario buildSensorFailureScenario();
    CertificationTestScenario buildFEPFaultScenario();
    CertificationTestScenario buildStallProtectionFaultScenario();
    CertificationTestScenario buildMultipleFaultScenario();
    CertificationTestScenario buildCPUOverloadScenario();
    CertificationTestScenario buildMemoryConstraintScenario();

    // Timing analysis helpers
    void analyzeTimingUnderFaults(const HILTestResults& hil_results,
                                 ComprehensiveTestResults& comprehensive_results);
    void correlateTimingWithFaults(const std::vector<double>& timing_history,
                                  const std::vector<RealTimeFaultConstraintValidation::FaultCondition>& active_faults,
                                  ComprehensiveTestResults& results);

    // Report generation
    void generateFaultTimingReport(const ComprehensiveTestResults& results,
                                  const std::string& output_file);
    void generateCertificationSummary(const ComprehensiveTestResults& results,
                                    const std::string& output_file);
    void generateDO178CEvidenceMatrix(const ComprehensiveTestResults& results,
                                     const std::string& output_file);
};

/**
 * @brief Automated timing bound verification report generator
 *
 * Generates comprehensive reports combining HIL test results with
 * formal timing verification for DO-178C certification.
 */
class AutomatedTimingBoundVerificationReporter {
public:
    struct TimingBoundReport {
        std::string report_id;
        std::string test_name;
        std::chrono::system_clock::time_point generation_time;

        // Timing bounds verification
        struct BoundVerification {
            std::string component;
            std::string function;
            double specified_bound_ms;
            double measured_wcet_ms;
            double analytical_wcet_ms;
            double worst_case_under_fault_ms;
            RealTimeFaultConstraintValidation::FaultCondition worst_case_fault;
            bool bound_met;
            double safety_margin_percent;
        };
        std::vector<BoundVerification> bound_verifications;

        // Statistical analysis
        struct TimingStatistics {
            std::string metric_name;
            double mean_ms;
            double median_ms;
            double std_dev_ms;
            double percentile_95_ms;
            double percentile_99_ms;
            double max_ms;
            size_t sample_count;
        };
        std::map<std::string, TimingStatistics> timing_statistics;

        // Fault impact analysis
        struct FaultImpactAnalysis {
            RealTimeFaultConstraintValidation::FaultCondition fault_type;
            std::string affected_component;
            double nominal_timing_ms;
            double fault_timing_ms;
            double degradation_percent;
            bool within_tolerance;
        };
        std::vector<FaultImpactAnalysis> fault_impacts;

        // Certification status
        bool all_bounds_verified;
        bool fault_tolerance_verified;
        std::vector<std::string> failed_verifications;
        std::vector<std::string> warnings;
    };

    AutomatedTimingBoundVerificationReporter();
    ~AutomatedTimingBoundVerificationReporter();

    /**
     * @brief Generate timing bound verification report
     */
    TimingBoundReport generateReport(
        const std::string& test_name,
        const HILTestResults& hil_results,
        const RealTimeFaultConstraintValidation::FaultTimingHealth& fault_health,
        const std::vector<TimingVerificationResult>& timing_results);

    /**
     * @brief Generate HTML report file
     */
    bool generateHTMLReport(const TimingBoundReport& report,
                           const std::string& output_file);

    /**
     * @brief Generate PDF report file (requires external PDF generator)
     */
    bool generatePDFReport(const TimingBoundReport& report,
                          const std::string& output_file);

    /**
     * @brief Generate JSON report for automated processing
     */
    bool generateJSONReport(const TimingBoundReport& report,
                           const std::string& output_file);

    /**
     * @brief Generate certification evidence summary
     */
    bool generateCertificationEvidence(
        const std::vector<TimingBoundReport>& reports,
        const std::string& output_directory);

private:
    // Report generation helpers
    void analyzeTimingBounds(const HILTestResults& hil_results,
                            const std::vector<TimingVerificationResult>& timing_results,
                            TimingBoundReport& report);

    void calculateTimingStatistics(const std::vector<double>& timing_data,
                                  TimingBoundReport::TimingStatistics& stats);

    void analyzeFaultImpact(const RealTimeFaultConstraintValidation::FaultTimingHealth& fault_health,
                           TimingBoundReport& report);

    std::string generateHTMLContent(const TimingBoundReport& report);
    std::string generateTimingChart(const TimingBoundReport::BoundVerification& verification);
    std::string generateStatisticsTable(const std::map<std::string,
                                       TimingBoundReport::TimingStatistics>& statistics);
};

/**
 * @brief Certification test suite builder
 */
class CertificationTestSuiteBuilder {
public:
    /**
     * @brief Build complete DO-178C DAL A test suite
     */
    static std::vector<CertificationTestScenario> buildDALATestSuite();

    /**
     * @brief Build complete DO-178C DAL B test suite
     */
    static std::vector<CertificationTestScenario> buildDALBTestSuite();

    /**
     * @brief Build fault tolerance test suite
     */
    static std::vector<CertificationTestScenario> buildFaultToleranceTestSuite();

    /**
     * @brief Build timing verification test suite
     */
    static std::vector<CertificationTestScenario> buildTimingVerificationTestSuite();

    /**
     * @brief Build performance boundary test suite
     */
    static std::vector<CertificationTestScenario> buildPerformanceBoundaryTestSuite();
};

} // namespace test
} // namespace ap

#endif // HIL_COMPREHENSIVE_CERTIFICATION_FRAMEWORK_H