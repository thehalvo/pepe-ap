#pragma once

#include <functional>
#include <memory>
#include <vector>
#include <map>
#include <string>
#include <chrono>
#include <random>
#include <limits>
#include <thread>
#include <atomic>
#include <mutex>

namespace autopilot {
namespace testing {

/**
 * @brief Comprehensive Robustness Testing Framework for DO-178C Certification
 * 
 * This framework provides advanced fault injection, boundary testing, and
 * stress testing capabilities to verify system robustness under adverse conditions.
 * Designed to meet DO-178C robustness testing requirements for DAL A systems.
 */

// Forward declarations
class FaultInjector;
class BoundaryTester;
class StressTester;
class RobustnessTestReport;

/**
 * @brief Types of faults that can be injected
 */
enum class FaultType {
    // Sensor Faults
    SENSOR_STUCK_VALUE,
    SENSOR_DRIFT,
    SENSOR_NOISE,
    SENSOR_SPIKE,
    SENSOR_OSCILLATION,
    SENSOR_TOTAL_FAILURE,
    
    // Communication Faults
    COMM_PACKET_LOSS,
    COMM_BIT_ERROR,
    COMM_DELAY,
    COMM_REORDERING,
    COMM_DUPLICATION,
    COMM_CORRUPTION,
    
    // Timing Faults
    TIMING_JITTER,
    TIMING_DEADLINE_MISS,
    TIMING_CLOCK_DRIFT,
    TIMING_RACE_CONDITION,
    
    // Memory Faults
    MEMORY_CORRUPTION,
    MEMORY_LEAK,
    MEMORY_EXHAUSTION,
    STACK_OVERFLOW,
    
    // Processing Faults
    CPU_OVERLOAD,
    ARITHMETIC_OVERFLOW,
    DIVIDE_BY_ZERO,
    NULL_POINTER,
    
    // System Faults
    POWER_BROWNOUT,
    POWER_SPIKE,
    TEMPERATURE_EXTREME,
    VIBRATION_EXCESSIVE,
    EMI_INTERFERENCE,
    
    // Software Faults
    EXCEPTION_THROWN,
    ASSERTION_FAILURE,
    DEADLOCK,
    LIVELOCK,
    PRIORITY_INVERSION
};

/**
 * @brief Fault injection configuration
 */
struct FaultConfig {
    FaultType type;
    double probability{1.0};  // Probability of fault occurring (0.0-1.0)
    std::chrono::milliseconds duration{1000};  // Duration of fault
    std::chrono::milliseconds onset_delay{0};  // Delay before fault starts
    double severity{1.0};  // Severity level (0.0-1.0)
    std::map<std::string, double> parameters;  // Fault-specific parameters
    
    // Certification requirements
    std::string requirement_id;  // DO-178C requirement being tested
    std::string safety_impact;   // Expected safety impact
    bool is_catastrophic{false}; // Whether fault could cause catastrophic failure
};

/**
 * @brief Boundary test configuration
 */
struct BoundaryTestConfig {
    std::string parameter_name;
    double min_value;
    double max_value;
    double nominal_value;
    
    // Test specific boundaries
    bool test_min{true};
    bool test_max{true};
    bool test_below_min{true};
    bool test_above_max{true};
    bool test_near_boundaries{true};
    
    // Boundary margins
    double boundary_margin{0.01};  // Percentage margin for near-boundary tests
    
    // Expected behavior
    std::function<bool(double)> validation_function;
    std::string expected_behavior;
};

/**
 * @brief Stress test configuration
 */
struct StressTestConfig {
    // Load parameters
    int concurrent_operations{100};
    std::chrono::milliseconds test_duration{60000};  // 1 minute default
    double target_cpu_usage{0.95};  // 95% CPU usage
    double target_memory_usage{0.90};  // 90% memory usage
    
    // Stress patterns
    enum class Pattern {
        CONSTANT,      // Constant load
        RAMP_UP,       // Gradually increase load
        RAMP_DOWN,     // Gradually decrease load
        SPIKE,         // Sudden spikes
        WAVE,          // Sinusoidal pattern
        RANDOM,        // Random variations
        BURST          // Burst patterns
    } pattern{Pattern::CONSTANT};
    
    // Monitoring
    std::chrono::milliseconds monitoring_interval{100};
    std::function<void(const std::string&)> log_callback;
};

/**
 * @brief Result of a robustness test
 */
struct RobustnessTestResult {
    bool passed{false};
    std::string test_name;
    FaultType fault_type{FaultType::SENSOR_STUCK_VALUE};
    
    // Timing metrics
    std::chrono::microseconds detection_time{0};
    std::chrono::microseconds recovery_time{0};
    std::chrono::microseconds total_test_time{0};
    
    // System behavior
    bool system_recovered{false};
    bool safe_state_maintained{false};
    bool performance_degraded{false};
    double performance_impact{0.0};  // Percentage impact
    
    // Errors and warnings
    std::vector<std::string> errors;
    std::vector<std::string> warnings;
    
    // Certification evidence
    std::string requirement_tested;
    std::string evidence_collected;
    bool meets_dal_a_criteria{false};
};

/**
 * @brief Advanced Fault Injector for comprehensive robustness testing
 */
class FaultInjector {
public:
    FaultInjector() = default;
    
    /**
     * @brief Configure a fault for injection
     */
    void configureFault(const std::string& target, const FaultConfig& config);
    
    /**
     * @brief Inject a single fault
     */
    void injectFault(const std::string& target);
    
    /**
     * @brief Inject multiple faults simultaneously
     */
    void injectMultipleFaults(const std::vector<std::string>& targets);
    
    /**
     * @brief Start continuous fault injection
     */
    void startContinuousInjection(const std::string& target, 
                                  std::chrono::milliseconds interval);
    
    /**
     * @brief Stop all fault injection
     */
    void stopAllInjection();
    
    /**
     * @brief Register a sensor for fault injection
     */
    template<typename T>
    void registerSensor(const std::string& name, T* sensor) {
        sensor_targets_[name] = [sensor](const FaultConfig& config) {
            injectSensorFault(sensor, config);
        };
    }
    
    /**
     * @brief Register a communication channel for fault injection
     */
    void registerCommChannel(const std::string& name, 
                           std::function<void(const FaultConfig&)> injector);
    
    /**
     * @brief Get fault injection statistics
     */
    struct Statistics {
        std::map<FaultType, int> fault_counts;
        std::map<FaultType, std::chrono::microseconds> total_durations;
        int total_faults_injected{0};
        int successful_recoveries{0};
        int system_failures{0};
    };
    
    Statistics getStatistics() const { return statistics_; }
    
private:
    template<typename T>
    static void injectSensorFault(T* sensor, const FaultConfig& config);
    
    void injectCommFault(const std::string& channel, const FaultConfig& config);
    void injectTimingFault(const FaultConfig& config);
    void injectMemoryFault(const FaultConfig& config);
    void injectProcessingFault(const FaultConfig& config);
    void injectSystemFault(const FaultConfig& config);
    
    std::map<std::string, FaultConfig> fault_configs_;
    std::map<std::string, std::function<void(const FaultConfig&)>> sensor_targets_;
    std::map<std::string, std::function<void(const FaultConfig&)>> comm_targets_;
    
    std::atomic<bool> injection_active_{false};
    std::vector<std::thread> injection_threads_;
    mutable std::mutex stats_mutex_;
    Statistics statistics_;
    
    std::mt19937 rng_{std::random_device{}()};
};

/**
 * @brief Boundary Testing Engine for edge case validation
 */
class BoundaryTester {
public:
    /**
     * @brief Add a parameter for boundary testing
     */
    void addParameter(const BoundaryTestConfig& config);
    
    /**
     * @brief Run boundary tests for all configured parameters
     */
    std::vector<RobustnessTestResult> runBoundaryTests();
    
    /**
     * @brief Run boundary test for specific parameter
     */
    RobustnessTestResult testParameter(const std::string& parameter_name);
    
    /**
     * @brief Test specific value for a parameter
     */
    bool testValue(const std::string& parameter_name, double value);
    
    /**
     * @brief Generate boundary test vectors
     */
    std::vector<double> generateTestVectors(const BoundaryTestConfig& config);
    
    /**
     * @brief Set system under test
     */
    template<typename System>
    void setSystemUnderTest(System* system) {
        system_test_function_ = [system](const std::string& param, double value) {
            return testSystemWithValue(system, param, value);
        };
    }
    
private:
    template<typename System>
    static bool testSystemWithValue(System* system, 
                                   const std::string& param, 
                                   double value);
    
    std::map<std::string, BoundaryTestConfig> parameters_;
    std::function<bool(const std::string&, double)> system_test_function_;
    
    // Test vector generation strategies
    std::vector<double> generateLinearVectors(const BoundaryTestConfig& config);
    std::vector<double> generateLogarithmicVectors(const BoundaryTestConfig& config);
    std::vector<double> generateRandomVectors(const BoundaryTestConfig& config);
};

/**
 * @brief Stress Testing Engine for load and performance validation
 */
class StressTester {
public:
    /**
     * @brief Configure stress test
     */
    void configure(const StressTestConfig& config);
    
    /**
     * @brief Run stress test
     */
    RobustnessTestResult runStressTest();
    
    /**
     * @brief Register workload generator
     */
    void registerWorkload(const std::string& name, 
                         std::function<void()> workload);
    
    /**
     * @brief Monitor system resources during test
     */
    struct ResourceMetrics {
        double cpu_usage{0.0};
        double memory_usage{0.0};
        double disk_io{0.0};
        double network_io{0.0};
        int thread_count{0};
        std::chrono::microseconds response_time{0};
    };
    
    ResourceMetrics getCurrentMetrics() const;
    
    /**
     * @brief Set resource limits
     */
    void setResourceLimits(double max_cpu, double max_memory);
    
private:
    void executeWorkloadPattern();
    void monitorResources();
    double calculateLoad(std::chrono::milliseconds elapsed);
    
    StressTestConfig config_;
    std::map<std::string, std::function<void()>> workloads_;
    
    std::atomic<bool> test_running_{false};
    std::vector<std::thread> workload_threads_;
    std::thread monitor_thread_;
    
    mutable std::mutex metrics_mutex_;
    std::vector<ResourceMetrics> metrics_history_;
    
    double max_cpu_usage_{1.0};
    double max_memory_usage_{1.0};
};

/**
 * @brief Comprehensive Robustness Test Suite
 */
class RobustnessTestSuite {
public:
    RobustnessTestSuite() 
        : fault_injector_(std::make_unique<FaultInjector>()),
          boundary_tester_(std::make_unique<BoundaryTester>()),
          stress_tester_(std::make_unique<StressTester>()) {}
    
    /**
     * @brief Add a robustness test scenario
     */
    void addScenario(const std::string& name, 
                    std::function<RobustnessTestResult()> test);
    
    /**
     * @brief Run all robustness tests
     */
    std::vector<RobustnessTestResult> runAllTests();
    
    /**
     * @brief Run specific test scenario
     */
    RobustnessTestResult runScenario(const std::string& name);
    
    /**
     * @brief Generate certification report
     */
    void generateCertificationReport(const std::string& filename);
    
    // Component access
    FaultInjector* getFaultInjector() { return fault_injector_.get(); }
    BoundaryTester* getBoundaryTester() { return boundary_tester_.get(); }
    StressTester* getStressTester() { return stress_tester_.get(); }
    
    /**
     * @brief Configure DO-178C compliance level
     */
    void setComplianceLevel(const std::string& level) { compliance_level_ = level; }
    
    /**
     * @brief Set safety criticality
     */
    void setSafetyCriticality(bool is_critical) { is_safety_critical_ = is_critical; }
    
private:
    std::unique_ptr<FaultInjector> fault_injector_;
    std::unique_ptr<BoundaryTester> boundary_tester_;
    std::unique_ptr<StressTester> stress_tester_;
    
    std::map<std::string, std::function<RobustnessTestResult()>> test_scenarios_;
    std::vector<RobustnessTestResult> test_results_;
    
    std::string compliance_level_{"DAL-A"};
    bool is_safety_critical_{true};
    
    // Certification evidence generation
    void generateDO178CEvidence(const RobustnessTestResult& result);
    void validateTestCoverage();
};

/**
 * @brief Robustness Test Report Generator
 */
class RobustnessTestReport {
public:
    /**
     * @brief Add test result to report
     */
    void addResult(const RobustnessTestResult& result);
    
    /**
     * @brief Generate HTML report
     */
    void generateHTMLReport(const std::string& filename);
    
    /**
     * @brief Generate JSON report
     */
    void generateJSONReport(const std::string& filename);
    
    /**
     * @brief Generate certification evidence
     */
    void generateCertificationEvidence(const std::string& filename);
    
    /**
     * @brief Get test summary
     */
    struct Summary {
        int total_tests{0};
        int passed_tests{0};
        int failed_tests{0};
        double pass_rate{0.0};
        
        // Fault injection summary
        std::map<FaultType, int> faults_tested;
        int total_faults_injected{0};
        int successful_fault_recoveries{0};
        
        // Timing summary
        std::chrono::microseconds avg_detection_time{0};
        std::chrono::microseconds avg_recovery_time{0};
        std::chrono::microseconds max_recovery_time{0};
        
        // Compliance summary
        bool meets_dal_a_requirements{false};
        std::vector<std::string> unmet_requirements;
    };
    
    Summary getSummary() const;
    
private:
    std::vector<RobustnessTestResult> results_;
    
    void generateExecutiveSummary(std::ostream& out);
    void generateDetailedResults(std::ostream& out);
    void generateComplianceMatrix(std::ostream& out);
};

} // namespace testing
} // namespace autopilot