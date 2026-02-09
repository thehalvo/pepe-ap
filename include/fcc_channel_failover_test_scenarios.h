#ifndef FCC_CHANNEL_FAILOVER_TEST_SCENARIOS_H
#define FCC_CHANNEL_FAILOVER_TEST_SCENARIOS_H

/**
 * @file fcc_channel_failover_test_scenarios.h
 * @brief Fault Injection and Channel Failover Test Scenarios for FCC
 *
 * DO-178C DAL A/B Verification Evidence:
 * - [VR-FCC-04]: Fault injection tests shall demonstrate correct channel failover
 *                with no unintended control surface commands
 * - [SR-FCC-05]: System shall continue providing valid control commands from healthy
 *                channels without significant transient disruptions when one channel
 *                fails or exhibits anomalous behavior
 * - [SR-FCC-06]: System shall detect and isolate failed channels within 200ms
 * - [SR-FCC-07]: System shall not produce uncommanded control surface movements
 *                exceeding +/- 2 degrees during channel failover
 *
 * This module provides fault injection test scenarios to validate FCC channel
 * failover behavior under various failure conditions per DO-178C requirements.
 */

#include <memory>
#include <vector>
#include <string>
#include <chrono>
#include <functional>
#include <map>
#include <random>

#include "ap_types.h"
#include "flight_control_computer.h"
#include "redundancy_manager.h"
#include "channel_failover_transient_analyzer.h"
#include "hil_test_framework.h"
#include "fcc_performance_requirements_monitor.h"

namespace ap {
namespace fcc {
namespace test {

/**
 * @brief Channel failure types for testing
 */
enum class ChannelFailureType {
    TOTAL_FAILURE,           // Complete channel failure
    PARTIAL_FAILURE,         // Degraded performance
    BYZANTINE_FAILURE,       // Incorrect outputs
    INTERMITTENT_FAILURE,    // Random failures
    TIMING_VIOLATION,        // Missed deadlines
    MEMORY_CORRUPTION,       // Data corruption
    COMMUNICATION_LOSS,      // Inter-channel comm failure
    SENSOR_DATA_LOSS,        // Input data unavailable
    ACTUATOR_FAULT,          // Output path failure
    POWER_INTERRUPTION       // Power supply issue
};

/**
 * @brief Failover test scenario configuration
 */
struct FailoverTestConfig {
    // Test parameters
    std::string scenario_name;
    std::string description;
    Milliseconds test_duration_ms = 60000;  // 1 minute default

    // Failure injection parameters
    std::vector<ChannelFailureType> failure_types_to_test;
    double failure_injection_rate = 0.1;  // Failures per second
    bool randomize_failure_timing = true;
    Milliseconds min_time_between_failures_ms = 1000;

    // Channel configuration
    size_t num_channels = 3;  // Primary, secondary, monitor
    std::vector<int> channels_to_fail = {0, 1};  // Which channels to test
    bool test_simultaneous_failures = false;

    // Performance requirements
    Milliseconds max_failover_time_ms = 100;  // DO-178C requirement
    double max_transient_deviation_deg = 5.0;
    double max_transient_rate_deg_per_sec = 10.0;

    // Monitoring configuration
    bool enable_transient_analysis = true;
    bool enable_performance_monitoring = true;
    bool enable_data_recording = true;
    std::string data_log_directory = "failover_test_logs";

    // Validation criteria
    bool require_zero_control_surface_glitches = true;
    bool require_continuous_operation = true;
    bool require_pilot_notification = true;
    Milliseconds max_pilot_notification_delay_ms = 500;
};

/**
 * @brief Failover test results
 */
struct FailoverTestResults {
    // Test summary
    bool all_tests_passed = false;
    size_t total_failovers_tested = 0;
    size_t successful_failovers = 0;
    size_t failed_failovers = 0;

    // Timing metrics
    Milliseconds worst_case_failover_time_ms = 0;
    Milliseconds average_failover_time_ms = 0;
    std::map<ChannelFailureType, Milliseconds> failover_time_by_type;

    // Transient behavior metrics
    double max_control_surface_deviation_deg = 0.0;
    double max_control_surface_rate_deg_per_sec = 0.0;
    size_t control_surface_glitches = 0;
    std::vector<TransientAnalysisResult> transient_analyses;

    // System stability metrics
    bool system_remained_stable = true;
    size_t unrecoverable_failures = 0;
    std::vector<std::string> stability_violations;

    // Channel health metrics
    std::map<int, size_t> failures_per_channel;
    std::map<int, double> channel_availability_percent;
    std::map<int, Milliseconds> channel_mtbf_ms;  // Mean time between failures

    // Detailed failure logs
    struct FailoverEvent {
        TimePoint timestamp;
        int source_channel;
        int target_channel;
        ChannelFailureType failure_type;
        Milliseconds failover_duration_ms;
        bool successful;
        std::string failure_reason;
        TransientAnalysisResult transient_analysis;
    };
    std::vector<FailoverEvent> failover_events;

    // Certification evidence
    bool meets_do178c_requirements = false;
    std::vector<std::string> requirement_violations;
};

/**
 * @brief Channel Failover Test Scenarios
 *
 * Test scenarios for validating FCC channel failover behavior under
 * various failure conditions per DO-178C requirements.
 *
 * @requirement [VR-FCC-04] Fault injection tests shall demonstrate correct channel
 *              failover with no unintended control surface commands
 * @requirement [SR-FCC-05] System shall continue providing valid control commands
 *              from healthy channels without significant transient disruptions
 * @requirement [SR-FCC-07] System shall not produce uncommanded control surface
 *              movements exceeding +/- 2 degrees during channel failover
 *
 * DAL: A (critical for redundancy validation)
 */
class FCCChannelFailoverTestScenarios {
public:
    FCCChannelFailoverTestScenarios();
    ~FCCChannelFailoverTestScenarios();

    /**
     * @brief Initialize test framework
     * @param redundancy_mgr Redundancy manager instance
     * @param transient_analyzer Transient analyzer instance
     * @return Status code
     */
    StatusCode initialize(
        std::shared_ptr<RedundancyManager> redundancy_mgr,
        std::shared_ptr<ChannelFailoverTransientAnalyzer> transient_analyzer);

    /**
     * @brief Register FCC channels for testing
     * @param channel_id Channel identifier
     * @param fcc FCC instance
     */
    void registerChannel(int channel_id, std::shared_ptr<FlightControlComputer> fcc);

    /**
     * @brief Run comprehensive failover test suite
     * @param config Test configuration
     * @return Test results
     */
    FailoverTestResults runComprehensiveTestSuite(const FailoverTestConfig& config);

    /**
     * @brief Run single failover scenario
     * @param failure_type Type of failure to inject
     * @param source_channel Channel to fail
     * @param target_channel Expected failover target
     * @return Test results
     */
    FailoverTestResults runSingleFailoverTest(
        ChannelFailureType failure_type,
        int source_channel,
        int target_channel);

    /**
     * @brief Test specific failure scenarios
     */
    FailoverTestResults testTotalChannelFailure();
    FailoverTestResults testByzantineFailure();
    FailoverTestResults testIntermittentFailures();
    FailoverTestResults testCascadingFailures();
    FailoverTestResults testSimultaneousFailures();
    FailoverTestResults testFailoverUnderLoad();
    FailoverTestResults testFailoverDuringManeuver();
    FailoverTestResults testPowerSupplyFailure();

    /**
     * @brief Inject specific failure into channel
     * @param channel_id Channel to fail
     * @param failure_type Type of failure
     * @param duration_ms Failure duration (0 for permanent)
     */
    void injectFailure(
        int channel_id,
        ChannelFailureType failure_type,
        Milliseconds duration_ms = 0);

    /**
     * @brief Clear injected failure
     * @param channel_id Channel to restore
     */
    void clearFailure(int channel_id);

    /**
     * @brief Monitor failover in real-time
     * @param callback Function called during failover
     */
    void setFailoverMonitorCallback(
        std::function<void(int, int, double)> callback);

    /**
     * @brief Generate certification test report
     * @param results Test results
     * @param output_file Report file path
     * @return true if successful
     */
    bool generateCertificationReport(
        const FailoverTestResults& results,
        const std::string& output_file);

    /**
     * @brief Validate results against DO-178C
     * @param results Test results to validate
     * @return Validation report
     */
    std::string validateAgainstDO178C(const FailoverTestResults& results) const;

    /**
     * @brief Create standard test configurations
     */
    static FailoverTestConfig createBasicFailoverConfig();
    static FailoverTestConfig createStressTestConfig();
    static FailoverTestConfig createCertificationConfig();
    static FailoverTestConfig createEnduranceConfig();

private:
    // Core components
    std::shared_ptr<RedundancyManager> redundancy_manager_;
    std::shared_ptr<ChannelFailoverTransientAnalyzer> transient_analyzer_;
    std::map<int, std::shared_ptr<FlightControlComputer>> fcc_channels_;

    // Test state
    bool test_running_ = false;
    FailoverTestConfig current_config_;
    FailoverTestResults current_results_;

    // Failure injection state
    struct InjectedFailure {
        ChannelFailureType type;
        TimePoint injection_time;
        Milliseconds duration_ms;
        bool active = true;
    };
    std::map<int, InjectedFailure> injected_failures_;
    std::mutex failure_mutex_;

    // Random number generation
    std::mt19937 rng_;
    std::uniform_real_distribution<double> uniform_dist_;

    // Monitoring
    std::function<void(int, int, double)> failover_monitor_callback_;
    std::thread monitoring_thread_;
    std::atomic<bool> monitoring_active_;

    // Test scenario implementations
    void executeFailoverSequence(int source_channel, int target_channel);
    void monitorFailoverTransient(int source_channel, int target_channel);
    void recordFailoverEvent(const FailoverTestResults::FailoverEvent& event);

    // Failure injection methods
    void injectTotalFailure(int channel_id);
    void injectPartialFailure(int channel_id);
    void injectByzantineFailure(int channel_id);
    void injectIntermittentFailure(int channel_id);
    void injectTimingViolation(int channel_id);
    void injectMemoryCorruption(int channel_id);
    void injectCommunicationLoss(int channel_id);
    void injectSensorDataLoss(int channel_id);
    void injectActuatorFault(int channel_id);
    void injectPowerInterruption(int channel_id);

    // Monitoring and analysis
    void monitoringLoop();
    TransientAnalysisResult analyzeFailoverTransient(
        int source_channel,
        int target_channel,
        TimePoint start_time,
        TimePoint end_time);

    // Validation methods
    bool validateFailoverTiming(Milliseconds failover_time) const;
    bool validateTransientBehavior(const TransientAnalysisResult& transient) const;
    bool validateSystemStability() const;
    bool validateChannelHealth(int channel_id) const;

    // Utility methods
    void initializeChannelStates();
    void collectPerformanceMetrics();
    void updateChannelAvailability(int channel_id, bool available);
    double calculateChannelMTBF(int channel_id) const;
    std::string getFailureTypeString(ChannelFailureType type) const;
};

/**
 * @brief Predefined test scenarios
 */
class FailoverTestScenarioLibrary {
public:
    /**
     * @brief DO-178C Table 2 test scenarios
     * These cover the mandatory failover tests for certification
     */
    static std::vector<FailoverTestConfig> getDO178CTestScenarios();

    /**
     * @brief Common failure mode test scenarios
     * Based on industry best practices and field data
     */
    static std::vector<FailoverTestConfig> getCommonFailureScenarios();

    /**
     * @brief Stress test scenarios
     * Push the system to its limits
     */
    static std::vector<FailoverTestConfig> getStressTestScenarios();

    /**
     * @brief Create custom scenario
     * @param name Scenario name
     * @param failures Failure types to test
     * @param simultaneous Test simultaneous failures
     * @return Test configuration
     */
    static FailoverTestConfig createCustomScenario(
        const std::string& name,
        const std::vector<ChannelFailureType>& failures,
        bool simultaneous = false);
};

/**
 * @brief Utilities for failover testing
 */
class FailoverTestUtils {
public:
    /**
     * @brief Analyze failover test results
     * @param results Test results
     * @return Statistical analysis
     */
    static std::string analyzeFailoverStatistics(const FailoverTestResults& results);

    /**
     * @brief Generate failover timing chart
     * @param results Test results
     * @param output_file Chart file path
     * @return true if successful
     */
    static bool generateFailoverTimingChart(
        const FailoverTestResults& results,
        const std::string& output_file);

    /**
     * @brief Compare failover performance
     * @param baseline Baseline results
     * @param current Current results
     * @return Comparison report
     */
    static std::string compareFailoverPerformance(
        const FailoverTestResults& baseline,
        const FailoverTestResults& current);

    /**
     * @brief Calculate system reliability metrics
     * @param results Test results
     * @return Reliability metrics (MTBF, availability, etc.)
     */
    static std::string calculateReliabilityMetrics(
        const FailoverTestResults& results);
};

} // namespace test
} // namespace fcc
} // namespace ap

#endif // FCC_CHANNEL_FAILOVER_TEST_SCENARIOS_H