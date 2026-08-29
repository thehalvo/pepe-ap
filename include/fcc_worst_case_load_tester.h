#ifndef FCC_WORST_CASE_LOAD_TESTER_H
#define FCC_WORST_CASE_LOAD_TESTER_H

#include <memory>
#include <vector>
#include <string>
#include <chrono>
#include <atomic>
#include <thread>
#include <mutex>
#include <random>
#include <functional>
#include <queue>

#include "ap_types.h"
#include "flight_control_computer.h"
#include "processor_utilization_meter.h"
#include "fcc_performance_requirements_monitor.h"
#include "sensor_interface.h"
#include "control_laws.h"

namespace ap {
namespace fcc {
namespace test {

/**
 * @brief Load profile types for worst-case testing
 */
enum class LoadProfileType {
    CONSTANT_HIGH,          // Constant high load
    BURST,                  // Periodic bursts of high load
    INCREASING_RAMP,        // Gradually increasing load
    RANDOM_SPIKES,          // Random load spikes
    OSCILLATING,            // Oscillating between high and low
    REALISTIC_WORST_CASE,   // Realistic worst-case scenario
    STRESS_TEST,            // Beyond normal limits
    ENDURANCE               // Long duration moderate load
};

/**
 * @brief Computational task types for load generation
 */
enum class ComputationalTaskType {
    CONTROL_LAW_CALCULATION,
    SENSOR_FUSION,
    FAULT_DETECTION,
    MODE_TRANSITION,
    REDUNDANCY_CHECK,
    ENVELOPE_PROTECTION,
    TRAJECTORY_PLANNING,
    DIAGNOSTIC_SELF_TEST,
    DATA_LOGGING,
    COMMUNICATION_PROCESSING
};

/**
 * @brief Load generation task
 */
struct LoadTask {
    ComputationalTaskType type;
    double computational_complexity;  // 0.0 to 1.0
    Milliseconds execution_time_ms;
    size_t memory_allocation_kb;
    bool requires_synchronization;
    std::function<void()> task_function;
};

/**
 * @brief Worst-case load test configuration
 */
struct WorstCaseLoadConfig {
    // Load profile settings
    LoadProfileType profile_type = LoadProfileType::REALISTIC_WORST_CASE;
    double target_cpu_utilization_percent = 95.0;
    double peak_cpu_utilization_percent = 99.0;
    Milliseconds test_duration_ms = 60000;  // 1 minute default

    // Concurrent operations
    size_t max_concurrent_tasks = 100;
    size_t sensor_update_rate_multiplier = 2;  // 2x normal rate
    size_t control_loop_iterations_per_cycle = 5;

    // Memory pressure
    size_t target_memory_usage_mb = 512;
    size_t memory_allocation_pattern_size_kb = 64;
    double memory_fragmentation_factor = 0.3;

    // I/O load
    size_t io_operations_per_second = 1000;
    size_t network_packets_per_second = 500;
    size_t bus_messages_per_second = 2000;

    // Interrupt load
    size_t interrupt_frequency_hz = 10000;
    double interrupt_jitter_percent = 20.0;

    // Cache stress
    bool enable_cache_thrashing = true;
    size_t cache_invalidation_frequency_hz = 100;

    // Timing constraints
    bool enforce_hard_real_time = true;
    Milliseconds max_acceptable_latency_ms = 20.0;
    Milliseconds max_acceptable_jitter_ms = 5.0;
};

/**
 * @brief Load test metrics
 */
struct LoadTestMetrics {
    // CPU metrics
    double actual_cpu_utilization_percent = 0.0;
    double peak_cpu_utilization_percent = 0.0;
    double average_cpu_utilization_percent = 0.0;
    std::vector<double> cpu_utilization_history;

    // Timing metrics
    size_t total_cycles_executed = 0;
    size_t cycles_meeting_deadline = 0;
    size_t deadline_misses = 0;
    Milliseconds worst_case_execution_time_ms = 0.0;
    Milliseconds average_execution_time_ms = 0.0;
    std::vector<Milliseconds> execution_time_history;

    // Memory metrics
    size_t peak_memory_usage_mb = 0;
    size_t average_memory_usage_mb = 0;
    size_t memory_allocation_failures = 0;
    double memory_fragmentation_percent = 0.0;

    // Task execution metrics
    std::map<ComputationalTaskType, size_t> tasks_executed;
    std::map<ComputationalTaskType, Milliseconds> task_execution_times;
    size_t tasks_dropped_due_to_overload = 0;

    // System stability metrics
    bool system_remained_stable = true;
    size_t recoverable_errors = 0;
    size_t critical_errors = 0;
    std::vector<std::string> error_log;

    // Performance degradation
    double control_accuracy_degradation_percent = 0.0;
    double response_time_degradation_percent = 0.0;
    double throughput_degradation_percent = 0.0;
};

/**
 * @brief FCC Worst-Case Load Tester
 *
 * Generates controlled computational loads to test FCC performance
 * under worst-case conditions per DO-178C requirements.
 *
 * DAL: A (critical for certification testing)
 */
class FCCWorstCaseLoadTester {
public:
    FCCWorstCaseLoadTester();
    ~FCCWorstCaseLoadTester();

    /**
     * @brief Initialize load tester
     * @param fcc FCC instance to test
     * @param config Load test configuration
     * @return Status code
     */
    StatusCode initialize(
        std::shared_ptr<FlightControlComputer> fcc,
        const WorstCaseLoadConfig& config);

    /**
     * @brief Start worst-case load test
     * @return true if test started successfully
     */
    bool startLoadTest();

    /**
     * @brief Stop load test
     */
    void stopLoadTest();

    /**
     * @brief Check if test is running
     * @return true if test is active
     */
    bool isTestRunning() const { return test_running_; }

    /**
     * @brief Get current test metrics
     * @return Current load test metrics
     */
    LoadTestMetrics getCurrentMetrics() const;

    /**
     * @brief Get final test results
     * @return Final metrics after test completion
     */
    LoadTestMetrics getFinalResults() const;

    /**
     * @brief Apply specific load profile
     * @param profile Load profile to apply
     * @param duration_ms Duration to maintain profile
     */
    void applyLoadProfile(LoadProfileType profile, Milliseconds duration_ms);

    /**
     * @brief Generate CPU load spike
     * @param intensity 0.0 to 1.0
     * @param duration_ms Spike duration
     */
    void generateCPUSpike(double intensity, Milliseconds duration_ms);

    /**
     * @brief Generate memory pressure
     * @param allocation_mb Memory to allocate
     * @param pattern Allocation pattern
     */
    void generateMemoryPressure(size_t allocation_mb, const std::string& pattern);

    /**
     * @brief Generate I/O load
     * @param operations_per_sec I/O operations rate
     */
    void generateIOLoad(size_t operations_per_sec);

    /**
     * @brief Simulate concurrent sensor updates
     * @param sensor_count Number of sensors
     * @param update_rate_hz Update rate per sensor
     */
    void simulateSensorFlood(size_t sensor_count, double update_rate_hz);

    /**
     * @brief Simulate mode transition storm
     * @param transitions_per_minute Rate of mode changes
     */
    void simulateModeTransitionStorm(size_t transitions_per_minute);

    /**
     * @brief Run predefined worst-case scenario
     * @param scenario_name Scenario identifier
     * @return Test metrics
     */
    LoadTestMetrics runPredefinedScenario(const std::string& scenario_name);

    /**
     * @brief Validate FCC meets requirements under load
     * @param metrics Test metrics to validate
     * @return Validation report
     */
    std::string validatePerformanceRequirements(const LoadTestMetrics& metrics) const;

    /**
     * @brief Generate detailed load test report
     * @param output_file Report file path
     * @return true if successful
     */
    bool generateLoadTestReport(const std::string& output_file) const;

    /**
     * @brief Register custom load task
     * @param task Custom task definition
     */
    void registerCustomLoadTask(const LoadTask& task);

    /**
     * @brief Set performance monitor for real-time tracking
     * @param monitor Performance monitor instance
     */
    void setPerformanceMonitor(
        std::shared_ptr<FCCPerformanceRequirementsMonitor> monitor);

private:
    // Configuration and state
    WorstCaseLoadConfig config_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<FCCPerformanceRequirementsMonitor> performance_monitor_;

    // Test execution state
    std::atomic<bool> test_running_;
    std::atomic<bool> stop_requested_;
    std::chrono::steady_clock::time_point test_start_time_;
    std::chrono::steady_clock::time_point test_end_time_;

    // Load generation threads
    std::vector<std::thread> load_threads_;
    std::thread monitor_thread_;
    std::thread profile_executor_thread_;

    // Task management
    std::queue<LoadTask> task_queue_;
    std::vector<LoadTask> custom_tasks_;
    std::mutex task_mutex_;

    // Metrics tracking
    LoadTestMetrics current_metrics_;
    mutable std::mutex metrics_mutex_;
    ProcessorUtilizationMeter processor_utilization_meter_;

    // Memory allocation tracking
    std::vector<std::unique_ptr<uint8_t[]>> memory_allocations_;
    size_t total_allocated_memory_ = 0;

    // Random number generation
    std::mt19937 rng_;
    std::uniform_real_distribution<double> uniform_dist_;

    // Load generation methods
    void loadGenerationLoop();
    void monitoringLoop();
    void executeLoadProfile(LoadProfileType profile);

    // Specific load generators
    void generateControlLawLoad();
    void generateSensorFusionLoad();
    void generateFaultDetectionLoad();
    void generateRedundancyCheckLoad();
    void generateEnvelopeProtectionLoad();
    void generateDiagnosticLoad();

    // Utility methods
    void executeTask(const LoadTask& task);
    void updateMetrics();
    double measureCPUUtilization();
    size_t measureMemoryUsage();
    void performIntensiveCalculation(double complexity);
    void allocateAndTouchMemory(size_t size_kb);
    void thrashCache();

    // Predefined scenarios
    LoadTask createControlLawTask(double complexity);
    LoadTask createSensorFusionTask(size_t sensor_count);
    LoadTask createFaultDetectionTask();
    LoadTask createModeTransitionTask();
    LoadTask createRedundancyCheckTask();

    // Validation helpers
    bool validateTimingRequirements(const LoadTestMetrics& metrics) const;
    bool validateCPURequirements(const LoadTestMetrics& metrics) const;
    bool validateMemoryRequirements(const LoadTestMetrics& metrics) const;
    bool validateStabilityRequirements(const LoadTestMetrics& metrics) const;
};

/**
 * @brief Factory for creating standard load test scenarios
 */
class LoadTestScenarioFactory {
public:
    static WorstCaseLoadConfig createNominalLoadConfig();
    static WorstCaseLoadConfig createHighLoadConfig();
    static WorstCaseLoadConfig createPeakLoadConfig();
    static WorstCaseLoadConfig createStressTestConfig();
    static WorstCaseLoadConfig createEnduranceTestConfig();
    static WorstCaseLoadConfig createCertificationTestConfig();

    static std::vector<LoadTask> createRealisticTaskMix();
    static std::vector<LoadTask> createWorstCaseTaskMix();
    static std::vector<LoadTask> createDiagnosticTaskMix();
};

/**
 * @brief Utilities for load testing
 */
class LoadTestUtils {
public:
    /**
     * @brief Analyze load test results for certification
     * @param metrics Test metrics
     * @param dal Target DAL level
     * @return Analysis report
     */
    static std::string analyzeCertificationCompliance(
        const LoadTestMetrics& metrics,
        ap::certification::DesignAssuranceLevel dal);

    /**
     * @brief Compare load test results
     * @param baseline Baseline metrics
     * @param current Current metrics
     * @return Comparison report
     */
    static std::string compareLoadTestResults(
        const LoadTestMetrics& baseline,
        const LoadTestMetrics& current);

    /**
     * @brief Generate load profile visualization
     * @param metrics Test metrics with history
     * @param output_file Output image file
     * @return true if successful
     */
    static bool generateLoadProfileVisualization(
        const LoadTestMetrics& metrics,
        const std::string& output_file);

    /**
     * @brief Calculate statistical summary
     * @param metrics Test metrics
     * @return Statistical summary
     */
    static std::string generateStatisticalSummary(const LoadTestMetrics& metrics);
};

} // namespace test
} // namespace fcc
} // namespace ap

#endif // FCC_WORST_CASE_LOAD_TESTER_H
