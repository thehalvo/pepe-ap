#ifndef CERTIFICATION_TEST_MODE_MANAGER_H
#define CERTIFICATION_TEST_MODE_MANAGER_H

#include "ap_types.h"
#include "autopilot_flight_director.h"
#include <chrono>
#include <map>
#include <memory>
#include <vector>
#include <functional>
#include <atomic>

namespace ap {

/**
 * @brief Test scenario types for certification demonstration
 */
enum class CertificationTestType : uint8_t {
    // Functional Tests
    MODE_TRANSITION_TEST,       // Test all mode transitions
    MODE_ENGAGEMENT_TIMING,     // Test 1-second engagement requirement
    PILOT_OVERRIDE_RESPONSE,    // Test 100ms pilot override requirement
    ANNUNCIATION_TIMING,        // Test 0.5s annunciation requirement
    
    // Performance Tests
    ALTITUDE_HOLD_ACCURACY,     // Test ±50ft accuracy requirement
    HEADING_HOLD_ACCURACY,      // Test ±2° accuracy requirement
    CONTROL_LOOP_TIMING,        // Test 20ms cycle time requirement
    SENSOR_LATENCY_TEST,        // Test 40ms sensor-to-actuator latency
    
    // Safety Tests
    ENVELOPE_PROTECTION_TEST,   // Test FEP intervention
    STALL_PROTECTION_TEST,      // Test stall warning and pusher
    MODE_REVERSION_TEST,        // Test automatic mode reversion
    FAULT_INJECTION_TEST,       // Test system response to failures
    
    // Integration Tests
    FMS_INTEGRATION_TEST,       // Test FMS command following
    VNAV_ACCURACY_TEST,         // Test vertical navigation accuracy
    LNAV_ACCURACY_TEST,         // Test lateral navigation accuracy
    APPROACH_COUPLING_TEST,     // Test approach mode performance
    
    // Stress Tests
    CPU_LOAD_TEST,             // Test 70% CPU utilization limit
    MEMORY_STRESS_TEST,        // Test memory allocation limits
    CONCURRENT_MODE_TEST,      // Test multiple simultaneous operations
    BOUNDARY_CONDITION_TEST    // Test edge cases and limits
};

/**
 * @brief Test execution state
 */
enum class TestExecutionState : uint8_t {
    NOT_STARTED,
    INITIALIZING,
    RUNNING,
    PAUSED,
    COMPLETED,
    FAILED,
    ABORTED
};

/**
 * @brief Test result with detailed metrics
 */
struct CertificationTestResult {
    CertificationTestType test_type;
    TestExecutionState final_state;
    bool passed;
    std::chrono::steady_clock::time_point start_time;
    std::chrono::steady_clock::time_point end_time;
    std::chrono::milliseconds duration;
    
    // Performance metrics
    double measured_value;
    double required_value;
    double tolerance;
    double margin_percentage;
    
    // Detailed results
    std::vector<std::string> test_steps;
    std::vector<std::string> violations;
    std::map<std::string, double> performance_metrics;
    
    // DO-178C compliance
    std::string requirement_id;
    std::string test_procedure_id;
    std::string evidence_file_path;
};

/**
 * @brief Test scenario configuration
 */
struct TestScenarioConfig {
    CertificationTestType test_type;
    std::string test_name;
    std::string description;
    std::vector<std::string> requirements_tested;
    std::chrono::milliseconds max_duration;
    bool requires_pilot_input;
    bool requires_fms_active;
    std::function<bool(const AircraftState&)> precondition_check;
};

/**
 * @brief Test execution context
 */
struct TestExecutionContext {
    CertificationTestType current_test;
    TestExecutionState state;
    uint32_t current_step;
    uint32_t total_steps;
    std::chrono::steady_clock::time_point step_start_time;
    AircraftState initial_state;
    AircraftState current_state;
    std::vector<std::string> execution_log;
    std::map<std::string, double> collected_metrics;
};

/**
 * @brief Certification Test Mode Manager
 * 
 * Provides built-in test modes for DO-178C certification demonstrations.
 * Enables systematic testing of all autopilot requirements with automatic
 * evidence generation and performance metric collection.
 * 
 * Key Features:
 * - Comprehensive test scenario library
 * - Automated test execution and monitoring
 * - Real-time performance metric collection
 * - DO-178C compliant evidence generation
 * - Integration with requirements traceability
 * 
 * DAL: B (hazardous failure condition) - test modes must not compromise safety
 */
class CertificationTestModeManager {
public:
    CertificationTestModeManager();
    ~CertificationTestModeManager();

    /**
     * @brief Initialize test mode manager with test scenarios
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Start a certification test
     * @param test_type Type of test to execute
     * @param initial_state Initial aircraft state for test
     * @return Status code indicating success or failure
     */
    StatusCode startTest(CertificationTestType test_type, 
                        const AircraftState& initial_state);

    /**
     * @brief Execute next test step
     * @param current_state Current aircraft state
     * @param mode_manager Reference to autopilot mode manager
     * @return Status code indicating test progress
     */
    StatusCode executeTestStep(const AircraftState& current_state,
                              class AutopilotFlightDirector& mode_manager);

    /**
     * @brief Pause current test execution
     * @return Status code
     */
    StatusCode pauseTest();

    /**
     * @brief Resume paused test
     * @return Status code
     */
    StatusCode resumeTest();

    /**
     * @brief Abort current test
     * @param reason Reason for abort
     * @return Status code
     */
    StatusCode abortTest(const std::string& reason);

    /**
     * @brief Get current test status
     * @return Current test execution context
     */
    TestExecutionContext getCurrentTestStatus() const;

    /**
     * @brief Get test results
     * @param test_type Type of test
     * @return Test results if available
     */
    std::optional<CertificationTestResult> getTestResult(
        CertificationTestType test_type) const;

    /**
     * @brief Get all test results
     * @return Map of all test results
     */
    std::map<CertificationTestType, CertificationTestResult> getAllTestResults() const;

    /**
     * @brief Generate certification evidence report
     * @param output_path Path to write report
     * @return Status code
     */
    StatusCode generateCertificationReport(const std::string& output_path);

    /**
     * @brief Check if test mode is active
     * @return True if any test is running
     */
    bool isTestModeActive() const;

    /**
     * @brief Get test scenario configuration
     * @param test_type Type of test
     * @return Test configuration if available
     */
    std::optional<TestScenarioConfig> getTestConfig(
        CertificationTestType test_type) const;

    /**
     * @brief Register custom test scenario
     * @param config Test scenario configuration
     * @return Status code
     */
    StatusCode registerTestScenario(const TestScenarioConfig& config);

    /**
     * @brief Set callback for test progress updates
     * @param callback Progress callback function
     */
    void setProgressCallback(
        std::function<void(const TestExecutionContext&)> callback);

private:
    /**
     * @brief Load default test scenarios
     */
    void loadDefaultTestScenarios();

    /**
     * @brief Execute mode transition test
     */
    StatusCode executeModeTransitionTest(const AircraftState& state,
                                        AutopilotFlightDirector& mode_manager);

    /**
     * @brief Execute timing requirement test
     */
    StatusCode executeTimingTest(const AircraftState& state,
                                AutopilotFlightDirector& mode_manager);

    /**
     * @brief Execute accuracy test
     */
    StatusCode executeAccuracyTest(const AircraftState& state,
                                  AutopilotFlightDirector& mode_manager);

    /**
     * @brief Execute fault injection test
     */
    StatusCode executeFaultInjectionTest(const AircraftState& state,
                                        AutopilotFlightDirector& mode_manager);

    /**
     * @brief Validate test preconditions
     */
    bool validateTestPreconditions(CertificationTestType test_type,
                                  const AircraftState& state);

    /**
     * @brief Record test metric
     */
    void recordMetric(const std::string& metric_name, double value);

    /**
     * @brief Log test step
     */
    void logTestStep(const std::string& step_description);

    /**
     * @brief Finalize test and generate result
     */
    void finalizeTest(bool passed);

    // Test scenario configurations
    std::map<CertificationTestType, TestScenarioConfig> test_scenarios_;
    
    // Test execution state
    std::unique_ptr<TestExecutionContext> current_test_context_;
    std::atomic<bool> test_active_{false};
    mutable std::mutex context_mutex_;
    
    // Test results storage
    std::map<CertificationTestType, CertificationTestResult> test_results_;
    mutable std::mutex results_mutex_;
    
    // Progress callback
    std::function<void(const TestExecutionContext&)> progress_callback_;
    
    // Test execution timers
    std::chrono::steady_clock::time_point test_start_time_;
    std::chrono::steady_clock::time_point last_step_time_;
    
    // Performance monitoring
    std::atomic<uint32_t> total_tests_run_{0};
    std::atomic<uint32_t> tests_passed_{0};
    std::atomic<uint32_t> tests_failed_{0};
};

} // namespace ap

#endif // CERTIFICATION_TEST_MODE_MANAGER_H