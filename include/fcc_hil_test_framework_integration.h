#ifndef FCC_HIL_TEST_FRAMEWORK_INTEGRATION_H
#define FCC_HIL_TEST_FRAMEWORK_INTEGRATION_H

#include <memory>
#include <vector>
#include <string>
#include <chrono>
#include <functional>
#include <map>
#include <atomic>
#include <thread>
#include <cstdint>
#include <mutex>

#include "ap_types.h"
#include "flight_control_computer.h"
#include "processor_utilization_meter.h"
#include "hil_test_framework.h"
#include "hil_hardware_interfaces.h"
#include "structural_coverage_analyzer.h"
#include "fcc_performance_requirements_monitor.h"
#include "redundancy_manager.h"
#include "channel_failover_transient_analyzer.h"
#include "reliability_compliance_validator.h"

namespace ap {
namespace fcc {
namespace test {

/**
 * @brief Enhanced HIL test configuration for FCC-specific testing
 */
struct FCCHILTestConfig : public ap::test::HILTestConfig {
    // Worst-case load testing parameters
    bool enable_worst_case_load_testing = true;
    double worst_case_cpu_load_percent = 95.0;
    size_t worst_case_concurrent_operations = 100;
    double worst_case_sensor_update_rate_hz = 100.0;

    // Channel failover testing parameters
    bool enable_channel_failover_testing = true;
    double failover_trigger_probability = 0.05;
    size_t min_failover_test_count = 10;
    Milliseconds max_failover_transient_time_ms = 100.0;

    // Structural coverage parameters
    bool enable_coverage_tracking = true;
    ap::DesignAssuranceLevel target_dal = ap::DesignAssuranceLevel::DAL_A;
    double required_mcdc_coverage_percent = 100.0;
    double required_decision_coverage_percent = 100.0;

    // Hardware interface testing
    bool enable_hardware_interface_testing = true;
    std::vector<std::string> hardware_interfaces_to_test = {
        "arinc429", "arinc664", "discrete_io", "analog_io", "can_bus"
    };

    // Certification compliance
    bool generate_do178c_evidence = true;
    bool generate_arp4754a_artifacts = true;
    std::string certification_output_directory = "fcc_certification_evidence";

    // Hardware interface probe requirements
    size_t hardware_interface_probe_count = 10;
    double max_hardware_interface_latency_ms = 20.0;
    double analog_input_tolerance_volts = 0.05;
};

/**
 * @brief Hardware access used by FCC HIL interface tests
 *
 * Implementations must exchange data with the configured physical interface.
 * For discrete and analog inputs, the backend must apply the requested stimulus
 * through the test fixture and return the sampled input value. Returning the
 * request without exercising the hardware does not provide interface evidence.
 */
class FCCHILHardwareInterfaceTestDevice {
public:
    virtual ~FCCHILHardwareInterfaceTestDevice() = default;

    virtual bool isPhysical() const noexcept { return false; }

    virtual bool isInterfaceAvailable(const std::string& interface_name) const = 0;

    virtual bool exchange(
        const std::string& interface_name,
        const std::vector<uint8_t>& request,
        std::vector<uint8_t>& response,
        std::chrono::microseconds timeout,
        std::string& failure_reason) = 0;
};

struct FCCHILHardwareInterfaceTestEvidence {
    bool available = false;
    bool passed = false;
    size_t probe_count = 0;
    size_t failed_probe_count = 0;
    double average_latency_ms = 0.0;
    double max_latency_ms = 0.0;
    std::vector<std::string> failure_reasons;
};

/**
 * @brief FCC-specific HIL test results
 */
struct FCCHILTestResults : public ap::test::HILTestResults {
    // Worst-case load test results
    struct WorstCaseLoadMetrics {
        double peak_cpu_utilization_percent = 0.0;
        double sustained_cpu_utilization_percent = 0.0;
        size_t max_concurrent_operations_handled = 0;
        size_t operations_dropped = 0;
        double worst_case_latency_ms = 0.0;
        bool meets_worst_case_requirements = false;
        std::vector<std::string> load_test_violations;
    } worst_case_metrics;

    // Channel failover test results
    struct ChannelFailoverMetrics {
        size_t total_failovers_tested = 0;
        size_t successful_failovers = 0;
        double max_transient_duration_ms = 0.0;
        double avg_transient_duration_ms = 0.0;
        double max_control_surface_deviation_deg = 0.0;
        bool all_failovers_successful = false;
        std::vector<TransientAnalysisResult> transient_analyses;
    } failover_metrics;

    // Structural coverage results
    struct CoverageMetrics {
        double statement_coverage_percent = 0.0;
        double decision_coverage_percent = 0.0;
        double mcdc_coverage_percent = 0.0;
        double function_coverage_percent = 0.0;
        bool meets_dal_requirements = false;
        size_t uncovered_critical_paths = 0;
        std::vector<ap::certification::CoverageGap> coverage_gaps;
    } coverage_metrics;

    // Hardware interface test results
    struct HardwareInterfaceMetrics {
        std::map<std::string, bool> interface_test_results;
        std::map<std::string, double> interface_latencies_ms;
        std::map<std::string, double> interface_max_latencies_ms;
        std::map<std::string, double> interface_error_rates;
        std::map<std::string, size_t> interface_probe_counts;
        std::map<std::string, size_t> interface_failed_probe_counts;
        std::map<std::string, std::vector<std::string>> interface_failure_reasons;
        bool physical_hardware = false;
        bool all_interfaces_operational = false;
    } hardware_metrics;

    // Certification evidence
    bool do178c_evidence_generated = false;
    bool arp4754a_artifacts_generated = false;
    std::vector<std::string> certification_artifacts;
};

/**
 * @brief FCC HIL Test Scenarios
 */
enum class FCCHILTestScenarioType {
    WORST_CASE_LOAD,
    CHANNEL_FAILOVER,
    STRUCTURAL_COVERAGE,
    HARDWARE_INTERFACE,
    COMPREHENSIVE_CERTIFICATION,
    PERFORMANCE_BOUNDARY,
    FAULT_TOLERANCE,
    TIMING_VERIFICATION,
    MEMORY_INTEGRITY,
    INTEGRATION_VALIDATION
};

/**
 * @brief Enhanced FCC HIL Test Framework Integration
 *
 * Provides comprehensive HIL testing capabilities specifically designed
 * for Flight Control Computer certification requirements including:
 * - Worst-case load testing
 * - Channel failover scenarios
 * - Structural coverage analysis
 * - Hardware interface validation
 *
 * DAL: A (certification-critical testing infrastructure)
 */
class FCCHILTestFrameworkIntegration {
public:
    FCCHILTestFrameworkIntegration();
    ~FCCHILTestFrameworkIntegration();

    /**
     * @brief Initialize FCC HIL test framework
     * @param config FCC-specific HIL configuration
     * @return Status code
     */
    StatusCode initialize(const FCCHILTestConfig& config);

    /**
     * @brief Register FCC instances for testing
     * @param primary_fcc Primary FCC channel
     * @param secondary_fcc Secondary FCC channel
     * @param monitor_fcc Optional monitor channel
     */
    void registerFCCChannels(
        std::shared_ptr<FlightControlComputer> primary_fcc,
        std::shared_ptr<FlightControlComputer> secondary_fcc,
        std::shared_ptr<FlightControlComputer> monitor_fcc = nullptr);

    /**
     * @brief Register redundancy manager for failover testing
     * @param redundancy_mgr Redundancy manager instance
     */
    void registerRedundancyManager(std::shared_ptr<RedundancyManager> redundancy_mgr);

    /**
     * @brief Register coverage analyzer for structural coverage tracking
     * @param coverage_analyzer Coverage analyzer instance
     */
    void registerCoverageAnalyzer(
        std::shared_ptr<ap::certification::StructuralCoverageAnalyzer> coverage_analyzer);

    /**
     * @brief Register the hardware device used for interface probes
     * @param device Interface hardware adapter or null when unavailable
     */
    void registerHardwareInterfaceTestDevice(
        std::shared_ptr<FCCHILHardwareInterfaceTestDevice> device);

    /**
     * @brief Run specific test scenario
     * @param scenario_type Type of test scenario
     * @return Test results
     */
    FCCHILTestResults runTestScenario(FCCHILTestScenarioType scenario_type);

    /**
     * @brief Run worst-case load testing
     * @return Test results
     */
    FCCHILTestResults runWorstCaseLoadTest();

    /**
     * @brief Run channel failover test scenarios
     * @return Test results
     */
    FCCHILTestResults runChannelFailoverTests();

    /**
     * @brief Run structural coverage analysis
     * @return Test results
     */
    FCCHILTestResults runStructuralCoverageAnalysis();

    /**
     * @brief Run hardware interface tests
     * @return Test results
     */
    FCCHILTestResults runHardwareInterfaceTests();

    /**
     * @brief Run comprehensive certification test suite
     * @return Test results
     */
    FCCHILTestResults runComprehensiveCertificationSuite();

    /**
     * @brief Generate worst-case computational load
     * @param duration_ms Test duration
     * @param load_profile Load profile to apply
     */
    void generateWorstCaseLoad(
        Milliseconds duration_ms,
        const std::string& load_profile = "maximum");

    /**
     * @brief Inject channel failure for failover testing
     * @param channel_id Channel to fail
     * @param failure_type Type of failure to inject
     */
    void injectChannelFailure(
        int channel_id,
        const std::string& failure_type = "total");

    /**
     * @brief Monitor real-time performance during test
     * @return Current performance metrics
     */
    struct RealTimePerformanceMetrics {
        double current_cpu_utilization_percent;
        double current_memory_usage_mb;
        double current_cycle_time_ms;
        size_t active_operations_count;
        std::map<std::string, double> subsystem_latencies_ms;
    };
    RealTimePerformanceMetrics getRealTimePerformance() const;

    /**
     * @brief Generate certification evidence package
     * @param output_directory Output directory for artifacts
     * @return true if successful
     */
    bool generateCertificationEvidence(const std::string& output_directory);

    /**
     * @brief Create custom test scenario
     * @param name Scenario name
     * @param setup_function Setup function
     * @param execution_function Test execution function
     * @param validation_function Result validation function
     * @return Test results
     */
    FCCHILTestResults runCustomScenario(
        const std::string& name,
        std::function<void()> setup_function,
        std::function<void()> execution_function,
        std::function<void(FCCHILTestResults&)> validation_function);

    /**
     * @brief Get comprehensive test report
     * @return Formatted test report
     */
    std::string generateComprehensiveTestReport() const;

    /**
     * @brief Verify timing requirements during test execution
     * @return Timing verification results
     */
    struct TimingVerificationResults {
        bool all_timing_met = true;
        std::map<std::string, double> component_execution_times_ms;
        std::map<std::string, size_t> timing_violation_counts;
        double worst_case_total_latency_ms = 0.0;
    };
    TimingVerificationResults verifyTimingRequirements() const;

private:
    // Configuration
    FCCHILTestConfig config_;

    // Core HIL framework
    std::unique_ptr<ap::test::HILTestFramework> hil_framework_;

    // FCC channels under test
    std::shared_ptr<FlightControlComputer> primary_fcc_;
    std::shared_ptr<FlightControlComputer> secondary_fcc_;
    std::shared_ptr<FlightControlComputer> monitor_fcc_;

    // Support systems
    std::shared_ptr<RedundancyManager> redundancy_manager_;
    std::shared_ptr<ap::certification::StructuralCoverageAnalyzer> coverage_analyzer_;
    std::shared_ptr<FCCPerformanceRequirementsMonitor> performance_monitor_;
    std::shared_ptr<ChannelFailoverTransientAnalyzer> transient_analyzer_;
    std::shared_ptr<FCCHILHardwareInterfaceTestDevice> hardware_interface_test_device_;
    mutable std::mutex hardware_interface_device_mutex_;

    // Test execution state
    std::atomic<bool> test_running_;
    std::thread load_generation_thread_;
    std::thread performance_monitoring_thread_;
    mutable std::mutex metrics_mutex_;

    // Test metrics
    std::vector<FCCHILTestResults> test_history_;
    RealTimePerformanceMetrics current_performance_;
    mutable ProcessorUtilizationMeter processor_utilization_meter_;

    // Worst-case load generation
    void generateCPULoad(double target_utilization_percent);
    void generateMemoryPressure(size_t target_mb);
    void generateConcurrentOperations(size_t operation_count);
    void generateSensorDataFlood(double rate_hz);

    // Channel failover test helpers
    void executeChannelFailoverSequence();
    TransientAnalysisResult analyzeFailoverTransient(
        int from_channel, int to_channel);

    // Coverage analysis helpers
    void instrumentCodeForCoverage();
    void collectCoverageData();
    ap::certification::StructuralCoverageMetrics analyzeCoverage();

    // Hardware interface test helpers
    FCCHILHardwareInterfaceTestEvidence testARINC429Interface(
        const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device) const;
    FCCHILHardwareInterfaceTestEvidence testARINC664Interface(
        const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device) const;
    FCCHILHardwareInterfaceTestEvidence testDiscreteIOInterface(
        const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device) const;
    FCCHILHardwareInterfaceTestEvidence testAnalogIOInterface(
        const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device) const;
    FCCHILHardwareInterfaceTestEvidence testCANBusInterface(
        const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device) const;

    FCCHILHardwareInterfaceTestEvidence runHardwareInterfaceProbe(
        const std::string& interface_name,
        const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device,
        const std::function<std::vector<uint8_t>(size_t)>& build_probe,
        const std::function<bool(const std::vector<uint8_t>&,
                                 const std::vector<uint8_t>&)>& validate_response) const;

    // Certification evidence generation
    void generateDO178CEvidencePackage(const std::string& output_dir);
    void generateARP4754AArtifacts(const std::string& output_dir);
    void generateTestProcedureDocuments(const std::string& output_dir);
    void generateTraceabilityMatrix(const std::string& output_dir);

    // Performance monitoring
    void updatePerformanceMetrics();
    double calculateCPUUtilization() const;
    double calculateMemoryUsage() const;

    // Test scenario builders
    ap::test::HILTestScenario buildWorstCaseLoadScenario();
    ap::test::HILTestScenario buildChannelFailoverScenario();
    ap::test::HILTestScenario buildCoverageScenario();
    ap::test::HILTestScenario buildHardwareInterfaceScenario();
    ap::test::HILTestScenario buildCertificationScenario();
};

/**
 * @brief Factory for creating standard FCC HIL test configurations
 */
class FCCHILTestConfigFactory {
public:
    static FCCHILTestConfig createDevelopmentConfig();
    static FCCHILTestConfig createIntegrationConfig();
    static FCCHILTestConfig createCertificationConfig();
    static FCCHILTestConfig createWorstCaseConfig();
    static FCCHILTestConfig createMinimalConfig();
};

/**
 * @brief Utilities for FCC HIL testing
 */
class FCCHILTestUtils {
public:
    /**
     * @brief Validate test results against DO-178C requirements
     * @param results Test results to validate
     * @param dal Target DAL level
     * @return Validation report
     */
    static std::string validateAgainstDO178C(
        const FCCHILTestResults& results,
        ap::certification::DesignAssuranceLevel dal);

    /**
     * @brief Compare test results between versions
     * @param baseline Baseline test results
     * @param current Current test results
     * @return Comparison report
     */
    static std::string compareTestResults(
        const FCCHILTestResults& baseline,
        const FCCHILTestResults& current);

    /**
     * @brief Generate test summary for certification review
     * @param results Test results
     * @param output_file Output file path
     * @return true if successful
     */
    static bool generateCertificationSummary(
        const std::vector<FCCHILTestResults>& results,
        const std::string& output_file);
};

} // namespace test
} // namespace fcc
} // namespace ap

#endif // FCC_HIL_TEST_FRAMEWORK_INTEGRATION_H
