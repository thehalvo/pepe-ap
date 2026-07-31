#pragma once

#include <functional>
#include <memory>
#include <vector>
#include <map>
#include <string>
#include <chrono>
#include <random>
#include <thread>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <variant>
#include <fstream>
#include <json/json.h>
#include "ap_types.h"
#include "certification_test_utilities.h"

namespace ap {
namespace fault_injection {

/**
 * @brief Comprehensive Fault Injection Test Framework
 *
 * This framework provides a centralized, extensible system for fault injection
 * testing across all autopilot components. It supports:
 * - Multiple fault types (sensor, communication, timing, system)
 * - Configurable fault scenarios with probabilistic injection
 * - Real-time fault injection during HIL/SIL testing
 * - Comprehensive logging and reporting
 * - DO-178C certification evidence generation
 *
 * Requirements addressed:
 * - DO-178C Section 6.4.3: Robustness Testing
 * - ARP4754A: System Safety Assessment fault scenarios
 */

// Forward declarations
class FaultInjectionEngine;
class FaultScenario;
class FaultReport;
class CertificationEvidenceCollector;

/**
 * @brief Comprehensive fault types covering all system aspects
 */
enum class FaultCategory {
    SENSOR,
    COMMUNICATION,
    TIMING,
    MEMORY,
    PROCESSING,
    SYSTEM,
    ENVIRONMENTAL,
    CONFIGURATION
};

/**
 * @brief Detailed fault types for each category
 */
enum class FaultType {
    // Sensor Faults
    SENSOR_FREEZE,          // Stuck at constant value
    SENSOR_DRIFT,           // Gradual deviation
    SENSOR_NOISE,           // Random noise injection
    SENSOR_SPIKE,           // Transient spikes
    SENSOR_OSCILLATION,     // Sinusoidal oscillation
    SENSOR_DROPOUT,         // Intermittent data loss
    SENSOR_BIAS,            // Constant offset
    SENSOR_SCALE_ERROR,     // Scaling factor error
    SENSOR_TOTAL_FAILURE,   // Complete sensor failure

    // Communication Faults
    COMM_PACKET_LOSS,       // Random packet drops
    COMM_BIT_ERROR,         // Bit flip errors
    COMM_LATENCY,           // Variable delays
    COMM_JITTER,            // Timing variations
    COMM_REORDERING,        // Packet reordering
    COMM_DUPLICATION,       // Duplicate packets
    COMM_CORRUPTION,        // Data corruption
    COMM_BANDWIDTH_LIMIT,   // Bandwidth constraints
    COMM_TOTAL_LOSS,        // Complete link failure

    // Timing Faults
    TIMING_OVERRUN,         // Task overrun
    TIMING_DEADLINE_MISS,   // Missed deadline
    TIMING_JITTER,          // Execution time variation
    TIMING_CLOCK_DRIFT,     // System clock drift
    TIMING_RACE_CONDITION,  // Race conditions
    TIMING_PRIORITY_INV,    // Priority inversion
    TIMING_STARVATION,      // Task starvation

    // Memory Faults
    MEMORY_CORRUPTION,      // Random corruption
    MEMORY_LEAK,            // Memory leak simulation
    MEMORY_EXHAUSTION,      // Out of memory
    MEMORY_FRAGMENTATION,   // Memory fragmentation
    STACK_OVERFLOW,         // Stack overflow
    HEAP_CORRUPTION,        // Heap corruption

    // Processing Faults
    CPU_OVERLOAD,           // High CPU usage
    ARITHMETIC_OVERFLOW,    // Integer/float overflow
    DIVIDE_BY_ZERO,         // Division by zero
    NULL_POINTER,           // Null pointer access
    INVALID_STATE,          // Invalid state transition
    EXCEPTION_UNHANDLED,    // Unhandled exception

    // System Faults
    POWER_BROWNOUT,         // Voltage drop
    POWER_SPIKE,            // Voltage spike
    POWER_LOSS,             // Complete power loss
    TEMPERATURE_HIGH,       // Over-temperature
    TEMPERATURE_LOW,        // Under-temperature
    VIBRATION_EXCESSIVE,    // Mechanical vibration
    EMI_INTERFERENCE,       // Electromagnetic interference
    RADIATION_SEU,          // Single event upset

    // Environmental Faults
    WIND_SHEAR,             // Sudden wind change
    TURBULENCE_SEVERE,      // Severe turbulence
    ICING_CONDITIONS,       // Ice accumulation
    VISIBILITY_LOSS,        // Reduced visibility
    GPS_JAMMING,            // GPS signal jamming
    GPS_SPOOFING,           // GPS signal spoofing

    // Configuration Faults
    CONFIG_CORRUPTION,      // Configuration file corruption
    CONFIG_MISMATCH,        // Version mismatch
    CONFIG_MISSING,         // Missing configuration
    PARAM_OUT_OF_RANGE,     // Parameter out of bounds
    CALIBRATION_ERROR       // Calibration drift
};

/**
 * @brief Fault severity levels
 */
enum class FaultSeverity {
    MINOR,      // Minor impact, system continues normally
    MODERATE,   // Noticeable impact, degraded performance
    MAJOR,      // Significant impact, safety features may engage
    CRITICAL,   // Critical impact, immediate action required
    CATASTROPHIC // Catastrophic impact, system failure possible
};

/**
 * @brief Fault injection point in the system
 */
struct FaultInjectionPoint {
    std::string component_id;       // Component identifier
    std::string interface_id;       // Interface/signal identifier
    FaultCategory category;         // Fault category
    std::vector<FaultType> supported_faults; // Supported fault types

    // Callback for fault injection
    std::function<void(FaultType, double)> inject_callback;

    // Callback for fault clearing
    std::function<void()> clear_callback;

    // Health check callback
    std::function<bool()> health_check;
};

/**
 * @brief Fault injection configuration
 */
struct FaultConfiguration {
    FaultType type;
    FaultSeverity severity;

    // Timing parameters
    std::chrono::milliseconds onset_delay{0};      // Delay before fault
    std::chrono::milliseconds duration{1000};      // Fault duration
    std::chrono::milliseconds ramp_time{0};        // Ramp up/down time

    // Probabilistic parameters
    double probability{1.0};            // Probability of occurrence (0-1)
    double intensity{1.0};              // Fault intensity (0-1)

    // Fault-specific parameters
    std::map<std::string, double> parameters;

    // Repetition parameters
    bool repeating{false};              // Repeat fault
    int repeat_count{1};                // Number of repetitions
    std::chrono::milliseconds repeat_interval{1000}; // Interval between repetitions

    // Certification metadata
    std::string requirement_id;         // DO-178C requirement
    std::string test_case_id;           // Test case identifier
    std::string expected_behavior;      // Expected system behavior
    bool safety_critical{false};        // Safety-critical fault
};

/**
 * @brief Fault scenario combining multiple faults
 */
class FaultScenario {
public:
    FaultScenario(const std::string& name, const std::string& description);

    // Add fault to scenario
    void addFault(const std::string& injection_point,
                  const FaultConfiguration& config,
                  std::chrono::milliseconds relative_time = std::chrono::milliseconds(0));

    // Add conditional fault (based on system state)
    void addConditionalFault(const std::string& injection_point,
                            const FaultConfiguration& config,
                            std::function<bool()> condition);

    // Add cascading fault (triggered by another fault)
    void addCascadingFault(const std::string& trigger_fault_id,
                          const std::string& injection_point,
                          const FaultConfiguration& config,
                          std::chrono::milliseconds delay = std::chrono::milliseconds(0));

    // Scenario metadata
    void setDuration(std::chrono::milliseconds duration) { duration_ = duration; }
    void setCertificationRelevant(bool relevant) { certification_relevant_ = relevant; }
    void setDALLevel(const std::string& dal) { dal_level_ = dal; }

    // Getters
    const std::string& getName() const { return name_; }
    const std::string& getDescription() const { return description_; }
    std::chrono::milliseconds getDuration() const { return duration_; }
    bool isCertificationRelevant() const { return certification_relevant_; }

    // Scenario validation
    bool validate() const;
    std::vector<std::string> getValidationErrors() const;

private:
    friend class FaultInjectionEngine;

    struct ScheduledFault {
        std::string injection_point;
        FaultConfiguration config;
        std::chrono::milliseconds time;
        std::function<bool()> condition;
        std::string trigger_id;
    };

    std::string name_;
    std::string description_;
    std::chrono::milliseconds duration_{60000}; // 1 minute default
    bool certification_relevant_{true};
    std::string dal_level_{"A"};

    std::vector<ScheduledFault> scheduled_faults_;
    std::map<std::string, std::vector<ScheduledFault>> cascading_faults_;
};

/**
 * @brief Fault injection result
 */
struct FaultInjectionResult {
    bool injected_successfully{false};
    std::chrono::microseconds injection_latency{0};
    std::string injection_point;
    FaultType fault_type;

    // System response
    bool detected_by_system{false};
    std::chrono::microseconds detection_time{0};
    bool recovered_successfully{false};
    std::chrono::microseconds recovery_time{0};

    // Impact assessment
    FaultSeverity actual_severity;
    std::vector<std::string> affected_components;
    std::map<std::string, double> performance_impact;

    // Safety assessment
    bool safety_maintained{true};
    std::vector<std::string> safety_violations;
    std::vector<std::string> mitigations_activated;
};

/**
 * @brief Comprehensive fault injection engine
 */
class FaultInjectionEngine {
public:
    FaultInjectionEngine();
    ~FaultInjectionEngine();

    // Initialization
    StatusCode initialize();
    void shutdown();

    // Registration
    void registerInjectionPoint(const FaultInjectionPoint& point);
    void unregisterInjectionPoint(const std::string& component_id,
                                 const std::string& interface_id);

    // Fault injection
    FaultInjectionResult injectFault(const std::string& injection_point,
                                     const FaultConfiguration& config);

    void clearFault(const std::string& injection_point);
    void clearAllFaults();

    // Scenario execution
    void executeScenario(const FaultScenario& scenario,
                        std::function<void(const FaultInjectionResult&)> result_callback);

    void stopScenario();
    bool isScenarioRunning() const;

    // Monitoring
    std::vector<std::string> getActiveFaults() const;
    std::map<std::string, FaultInjectionPoint> getInjectionPoints() const;

    // Statistics
    struct Statistics {
        int total_faults_injected{0};
        int successful_injections{0};
        int failed_injections{0};
        std::map<FaultType, int> fault_type_counts;
        std::map<FaultSeverity, int> severity_counts;
        std::chrono::microseconds total_injection_time{0};
        std::chrono::microseconds average_injection_latency{0};
    };

    Statistics getStatistics() const;
    void resetStatistics();

    // Configuration
    void setRandomSeed(unsigned int seed);
    void setMaxConcurrentFaults(int max) { max_concurrent_faults_ = max; }
    void setLoggingEnabled(bool enabled) { logging_enabled_ = enabled; }
    void setLogFile(const std::string& filename);

private:
    // Internal fault management
    struct ActiveFault {
        std::string injection_point;
        FaultConfiguration config;
        std::chrono::steady_clock::time_point start_time;
        std::chrono::steady_clock::time_point end_time;
        std::thread injection_thread;
        std::atomic<bool> active{true};
    };

    // Injection implementation
    void injectFaultImpl(const std::string& injection_point,
                        const FaultConfiguration& config,
                        std::shared_ptr<ActiveFault> fault);

    void scheduleFault(const FaultScenario::ScheduledFault& fault,
                      std::chrono::steady_clock::time_point scenario_start);

    void monitorFault(std::shared_ptr<ActiveFault> fault);

    // Fault-specific injection methods
    void injectSensorFault(const FaultInjectionPoint& point,
                          const FaultConfiguration& config,
                          std::shared_ptr<ActiveFault> fault);

    void injectCommFault(const FaultInjectionPoint& point,
                        const FaultConfiguration& config,
                        std::shared_ptr<ActiveFault> fault);

    void injectTimingFault(const FaultInjectionPoint& point,
                          const FaultConfiguration& config,
                          std::shared_ptr<ActiveFault> fault);

    // Utility methods
    double generateFaultValue(FaultType type, double intensity,
                            double current_value, double time_factor);

    bool shouldInjectFault(double probability);

    void logFaultEvent(const std::string& event_type,
                      const std::string& injection_point,
                      const FaultConfiguration& config,
                      const std::string& details = "");

    // Member variables
    std::map<std::string, FaultInjectionPoint> injection_points_;
    std::map<std::string, std::shared_ptr<ActiveFault>> active_faults_;

    std::atomic<bool> initialized_{false};
    std::atomic<bool> scenario_running_{false};
    int max_concurrent_faults_{10};

    mutable std::mutex engine_mutex_;
    std::condition_variable scenario_cv_;
    std::thread scenario_thread_;

    // Random number generation
    std::mt19937 rng_;
    std::uniform_real_distribution<double> probability_dist_{0.0, 1.0};

    // Statistics
    mutable std::mutex stats_mutex_;
    Statistics statistics_;

    // Logging
    bool logging_enabled_{true};
    std::ofstream log_file_;
    std::mutex log_mutex_;
};

/**
 * @brief Fault injection test report
 */
class FaultReport {
public:
    FaultReport(const std::string& test_name);

    // Add results
    void addResult(const FaultInjectionResult& result);
    void addScenarioResult(const std::string& scenario_name,
                          const std::vector<FaultInjectionResult>& results);

    // Analysis
    void analyzeSystemResilience();
    void analyzeSafetyImpact();
    void analyzePerformanceImpact();

    // Report generation
    void generateHTMLReport(const std::string& filename);
    void generateJSONReport(const std::string& filename);
    void generateCertificationEvidence(const std::string& filename);

    // Summary statistics
    struct Summary {
        int total_faults_injected{0};
        int faults_detected{0};
        int successful_recoveries{0};
        int safety_violations{0};

        double detection_rate{0.0};
        double recovery_rate{0.0};
        double safety_maintenance_rate{0.0};

        std::chrono::microseconds average_detection_time{0};
        std::chrono::microseconds average_recovery_time{0};
        std::chrono::microseconds max_recovery_time{0};

        std::map<FaultType, int> fault_type_summary;
        std::map<FaultSeverity, double> severity_impact;

        bool meets_dal_a_requirements{false};
        std::vector<std::string> compliance_gaps;
    };

    Summary getSummary() const;

private:
    std::string test_name_;
    std::vector<FaultInjectionResult> results_;
    std::map<std::string, std::vector<FaultInjectionResult>> scenario_results_;

    Summary summary_;

    void updateSummary();
    void generateExecutiveSummary(std::ostream& out);
    void generateComplianceMatrix(std::ostream& out);
    void generateDetailedAnalysis(std::ostream& out);
};

/**
 * @brief Certification evidence collector for DO-178C compliance
 */
class CertificationEvidenceCollector {
public:
    CertificationEvidenceCollector();

    // Evidence collection
    void collectFaultInjectionEvidence(const FaultScenario& scenario,
                                      const std::vector<FaultInjectionResult>& results);

    void collectRobustnessEvidence(const std::string& requirement_id,
                                  const FaultConfiguration& config,
                                  const FaultInjectionResult& result);

    // DO-178C objective mapping
    void mapToObjective(const std::string& test_id,
                       const std::string& objective_id);

    // Evidence generation
    void generateObjectiveComplianceReport(const std::string& filename);
    void generateTraceabilityMatrix(const std::string& filename);
    void generateTestCoverageReport(const std::string& filename);

    // Compliance assessment
    struct ComplianceStatus {
        std::map<std::string, bool> objectives_met;
        std::map<std::string, double> coverage_percentages;
        std::vector<std::string> missing_tests;
        std::vector<std::string> failed_requirements;
        bool dal_a_compliant{false};
    };

    ComplianceStatus assessCompliance() const;

private:
    struct Evidence {
        std::string test_id;
        std::string requirement_id;
        std::string objective_id;
        FaultConfiguration fault_config;
        FaultInjectionResult result;
        std::chrono::system_clock::time_point timestamp;
        bool passed{false};
    };

    std::vector<Evidence> collected_evidence_;
    std::map<std::string, std::vector<std::string>> objective_mappings_;
    std::map<std::string, std::vector<std::string>> requirement_tests_;

    static const std::map<std::string, std::string> DO178C_OBJECTIVES;
};

/**
 * @brief Factory for creating standard fault scenarios
 */
class FaultScenarioFactory {
public:
    // Sensor fault scenarios
    static FaultScenario createSensorFailureScenario();
    static FaultScenario createMultipleSensorDriftScenario();
    static FaultScenario createIntermittentSensorScenario();

    // Communication fault scenarios
    static FaultScenario createCommDegradationScenario();
    static FaultScenario createCommLossScenario();

    // System fault scenarios
    static FaultScenario createPowerDisturbanceScenario();
    static FaultScenario createEnvironmentalStressScenario();

    // Combined scenarios
    static FaultScenario createWorstCaseScenario();
    static FaultScenario createCascadingFailureScenario();

    // Certification-specific scenarios
    static std::vector<FaultScenario> createDO178CScenarios();
    static std::vector<FaultScenario> createDALAScenarios();
};

} // namespace fault_injection
} // namespace ap