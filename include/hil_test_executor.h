#pragma once

#include <memory>
#include <vector>
#include <string>
#include <functional>
#include <chrono>
#include <thread>
#include <atomic>
#include <map>
#include <limits>
#include <mutex>
#include "hil_test_framework.h"
#include "wcet_analysis_tools.h"
#include "certification.h"
#include "real_time_monitoring.h"

namespace ap {
namespace test {

/**
 * @brief Real-time HIL test execution engine with WCET monitoring
 * 
 * Provides real-time execution capabilities for HIL tests with integrated
 * WCET analysis and DO-178C certification compliance monitoring
 */
class HILTestExecutor {
public:
    /**
     * @brief Real-time execution configuration
     */
    struct RTExecutionConfig {
        bool enable_real_time_priority = true;      // Set real-time scheduling priority
        int rt_priority_level = 90;                 // Real-time priority (1-99)
        bool enable_cpu_affinity = true;            // Pin to specific CPU core
        int cpu_core = 0;                           // CPU core to use
        bool enable_memory_locking = true;          // Lock memory to prevent paging
        size_t memory_pool_size_mb = 256;          // Pre-allocated memory pool
        bool enable_wcet_monitoring = true;         // Enable WCET violation detection
        bool enable_jitter_analysis = true;         // Enable execution jitter analysis
        double max_acceptable_jitter_ms = 1.0;      // Maximum acceptable jitter
    };

    /**
     * @brief WCET monitoring configuration
     */
    struct WCETMonitoringConfig {
        bool enable_online_monitoring = true;       // Monitor WCET during execution
        bool enable_violation_recording = true;     // Record WCET violations
        bool abort_on_wcet_violation = false;       // Abort test on violation
        double wcet_safety_margin = 1.2;           // 20% safety margin
        std::map<std::string, double> function_wcet_limits_ns; // Per-function limits
    };

    /**
     * @brief HIL hardware interface configuration
     */
    struct HardwareInterfaceConfig {
        enum class InterfaceType {
            ARINC429,
            ARINC629,
            ARINC664,    // AFDX
            MIL_STD_1553,
            CAN_AEROSPACE,
            ETHERNET_AVB,
            CUSTOM
        };
        
        InterfaceType type;
        std::string device_path;
        std::map<std::string, std::string> parameters;
        double max_latency_ms;
        bool enable_error_injection;
    };

    /**
     * @brief Test execution statistics
     */
    struct ExecutionStatistics {
        // Timing statistics
        double min_cycle_time_ms = std::numeric_limits<double>::max();
        double max_cycle_time_ms = 0.0;
        double mean_cycle_time_ms = 0.0;
        double stddev_cycle_time_ms = 0.0;
        double jitter_ms = 0.0;
        
        // WCET statistics
        std::map<std::string, double> max_execution_times_ns;
        std::map<std::string, int> wcet_violation_counts;
        std::map<std::string, double> wcet_margins;
        
        // Performance statistics
        double cpu_utilization_percent = 0.0;
        double memory_usage_mb = 0.0;
        int context_switches = 0;
        int cache_misses = 0;
        
        // Test progress
        int total_cycles_executed = 0;
        int successful_cycles = 0;
        int failed_cycles = 0;
        std::chrono::duration<double> total_execution_time;

        bool test_passed = false;
        std::string test_case_id;
        std::vector<std::string> requirement_ids;
        HILTestResults hil_results;
    };

public:
    HILTestExecutor();
    ~HILTestExecutor();

    /**
     * @brief Configure real-time execution parameters
     * @param config Real-time execution configuration
     * @return true if configuration successful
     */
    bool configureRTExecution(const RTExecutionConfig& config);

    /**
     * @brief Configure WCET monitoring
     * @param config WCET monitoring configuration
     */
    void configureWCETMonitoring(const WCETMonitoringConfig& config);

    /**
     * @brief Add hardware interface
     * @param name Interface name
     * @param config Hardware interface configuration
     * @return true if interface added successfully
     */
    bool addHardwareInterface(const std::string& name, 
                             const HardwareInterfaceConfig& config);

    /**
     * @brief Execute HIL test with real-time constraints
     * @param test_framework HIL test framework instance
     * @param scenario Test scenario to execute
     * @return Execution statistics
     */
    ExecutionStatistics executeTest(HILTestFramework* test_framework,
                                   const HILTestScenario& scenario);

    /**
     * @brief Execute certification test suite
     * @param test_framework HIL test framework instance
     * @return Map of test name to execution statistics
     */
    std::map<std::string, ExecutionStatistics> executeCertificationSuite(
        HILTestFramework* test_framework);

    /**
     * @brief Start continuous monitoring mode
     * @param test_framework HIL test framework instance
     */
    void startContinuousMonitoring(HILTestFramework* test_framework);

    /**
     * @brief Stop continuous monitoring
     */
    void stopContinuousMonitoring();

    /**
     * @brief Get current execution statistics
     * @return Current execution statistics
     */
    ExecutionStatistics getCurrentStatistics() const;

    /**
     * @brief Generate certification evidence report
     * @param output_file Output file path
     */
    void generateCertificationEvidence(const std::string& output_file);

private:
    // Real-time execution helpers
    bool setupRealTimeEnvironment();
    void teardownRealTimeEnvironment();
    bool setRealTimePriority(int priority);
    bool setCPUAffinity(int cpu_core);
    bool lockMemory(size_t size_mb);
    
    // WCET monitoring helpers
    void startWCETMonitoring();
    void stopWCETMonitoring();
    void recordFunctionExecution(const std::string& function_name,
                                double execution_time_ns);
    bool checkWCETViolation(const std::string& function_name,
                           double execution_time_ns);
    
    // Hardware interface helpers
    bool initializeHardwareInterfaces();
    void shutdownHardwareInterfaces();
    
    // Statistics collection
    void updateStatistics(double cycle_time_ms);
    void recordCPUStatistics();
    void recordMemoryStatistics();
    
    // Data members
    RTExecutionConfig rt_config_;
    WCETMonitoringConfig wcet_config_;
    std::map<std::string, HardwareInterfaceConfig> hw_interfaces_;
    
    std::atomic<bool> monitoring_active_;
    std::thread monitoring_thread_;
    
    mutable std::mutex stats_mutex_;
    ExecutionStatistics current_stats_;
    
    // WCET analysis integration
    WCETAnalysisTools* wcet_analyzer_;
    std::map<std::string, WCETProfiler> function_profilers_;
    
    // Real-time resources
    void* memory_pool_;
    size_t memory_pool_size_;
    std::thread::native_handle_type rt_thread_handle_;
};

/**
 * @brief HIL test scenario builder for certification tests
 */
class HILCertificationScenarioBuilder {
public:
    /**
     * @brief Build FCC latency validation scenario
     * @return Test scenario
     */
    static HILTestScenario buildFCCLatencyScenario();

    /**
     * @brief Build sensor fault detection scenario
     * @return Test scenario
     */
    static HILTestScenario buildSensorFaultScenario();

    /**
     * @brief Build envelope protection response scenario
     * @return Test scenario
     */
    static HILTestScenario buildEnvelopeProtectionScenario();

    /**
     * @brief Build stall protection timing scenario
     * @return Test scenario
     */
    static HILTestScenario buildStallProtectionScenario();

    /**
     * @brief Build mode transition timing scenario
     * @return Test scenario
     */
    static HILTestScenario buildModeTransitionScenario();

    /**
     * @brief Build CPU utilization validation scenario
     * @return Test scenario
     */
    static HILTestScenario buildCPUUtilizationScenario();

    /**
     * @brief Build complete DO-178C certification scenario
     * @return Vector of all certification scenarios
     */
    static std::vector<HILTestScenario> buildCertificationSuite();

private:
    // Helper methods for scenario construction
    static void setupNominalFlightConditions();
    static void setupCriticalFlightConditions();
    static void injectSensorFaults();
    static void triggerEnvelopeExceedance();
    static void triggerStallCondition();
};

/**
 * @brief HIL performance analyzer for certification reporting
 */
class HILPerformanceAnalyzer {
public:
    /**
     * @brief Analyze timing performance against requirements
     * @param stats Execution statistics
     * @param requirements Timing requirements
     * @return Analysis report
     */
    static std::string analyzeTimingPerformance(
        const HILTestExecutor::ExecutionStatistics& stats,
        const std::map<std::string, double>& requirements);

    /**
     * @brief Analyze WCET compliance
     * @param stats Execution statistics
     * @return WCET compliance report
     */
    static std::string analyzeWCETCompliance(
        const HILTestExecutor::ExecutionStatistics& stats);

    /**
     * @brief Generate DO-178C evidence package
     * @param test_results Map of test scenarios to statistics
     * @param output_dir Output directory
     */
    static void generateDO178CEvidence(
        const std::map<std::string, HILTestExecutor::ExecutionStatistics>& test_results,
        const std::string& output_dir);

    /**
     * @brief Validate performance against certification requirements
     * @param stats Execution statistics
     * @return true if all requirements met
     */
    static bool validateCertificationRequirements(
        const HILTestExecutor::ExecutionStatistics& stats);
};

/**
 * @brief HIL test automation for continuous integration
 */
class HILTestAutomation {
public:
    /**
     * @brief Configuration for automated testing
     */
    struct AutomationConfig {
        bool enable_nightly_tests = true;
        bool enable_commit_tests = false;
        bool enable_performance_regression = true;
        double performance_regression_threshold = 0.1; // 10% threshold
        std::string results_database_path;
        std::string notification_email;
    };

    /**
     * @brief Configure test automation
     * @param config Automation configuration
     */
    static void configure(const AutomationConfig& config);

    /**
     * @brief Run automated test suite
     * @return true if all tests passed
     */
    static bool runAutomatedTests();

    /**
     * @brief Compare results against baseline
     * @param current Current test results
     * @param baseline Baseline test results
     * @return Comparison report
     */
    static std::string compareWithBaseline(
        const std::map<std::string, HILTestExecutor::ExecutionStatistics>& current,
        const std::map<std::string, HILTestExecutor::ExecutionStatistics>& baseline);

    /**
     * @brief Update performance baseline
     * @param results New baseline results
     */
    static void updateBaseline(
        const std::map<std::string, HILTestExecutor::ExecutionStatistics>& results);
};

} // namespace test
} // namespace ap
