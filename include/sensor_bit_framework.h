#ifndef SENSOR_BIT_FRAMEWORK_H
#define SENSOR_BIT_FRAMEWORK_H

#include "ap_types.h"
#include "sensor_interface.h"
#include "sensor_periodic_bit.h"
#include "certification.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>
#include <unordered_map>
#include <functional>
#include <atomic>
#include <queue>

namespace ap {

/**
 * @brief Comprehensive Built-In Test (BIT) Framework for Sensors
 * 
 * Implements complete BIT functionality including:
 * - Power-on self-tests (POST)
 * - Continuous built-in tests (CBIT)
 * - Initiated built-in tests (IBIT)
 * - Maintenance built-in tests (MBIT)
 * 
 * Compliant with DO-178C DAL A/B requirements for sensor validation
 * and fault detection per Section 3.1 and 3.3.
 * 
 * DAL: A (catastrophic failure condition)
 */
class SensorBITFramework {
public:
    /**
     * @brief BIT categories per DO-178C and ARP4754A
     */
    enum class BITCategory {
        POWER_ON_SELF_TEST,      // POST - Run at power up
        CONTINUOUS_BIT,          // CBIT - Run continuously during operation
        INITIATED_BIT,           // IBIT - Run on demand
        MAINTENANCE_BIT,         // MBIT - Run during maintenance
        PREFLIGHT_BIT           // PBIT - Run before flight
    };
    
    /**
     * @brief BIT test types covering all sensor failure modes
     */
    enum class BITTestType {
        // Hardware tests
        CONNECTIVITY_TEST,       // Verify physical connection
        POWER_SUPPLY_TEST,      // Check voltage/current levels
        TEMPERATURE_TEST,       // Check operating temperature
        COMMUNICATION_TEST,     // Verify data link integrity
        MEMORY_TEST,           // RAM/ROM/EEPROM integrity
        
        // Data validation tests
        RANGE_TEST,            // Check data within valid range
        RATE_TEST,             // Check rate of change
        NOISE_TEST,            // Analyze signal noise
        DRIFT_TEST,            // Detect calibration drift
        STUCK_VALUE_TEST,      // Detect frozen/stuck data
        
        // Timing tests
        LATENCY_TEST,          // Measure data latency
        UPDATE_RATE_TEST,      // Verify update frequency
        TIME_SYNC_TEST,        // Check time synchronization
        
        // Redundancy tests
        CROSS_CHANNEL_TEST,    // Compare redundant channels
        VOTING_INTEGRITY_TEST, // Verify voting logic
        FAILOVER_TEST,        // Test failover mechanisms
        
        // Analytical tests
        ANALYTICAL_COMPARISON, // Compare with models
        RESIDUAL_TEST,        // Check model residuals
        COVARIANCE_TEST,      // Check estimation covariance
        
        // System integration tests
        END_TO_END_TEST,      // Full data path test
        LOOP_BACK_TEST,       // Hardware loopback test
        REFERENCE_SIGNAL_TEST  // Known signal injection
    };
    
    /**
     * @brief BIT test result with detailed diagnostics
     */
    struct BITTestResult {
        BITTestType test_type;
        BITCategory category;
        std::string sensor_id;
        std::string test_name;
        bool passed;
        double confidence_level;     // 0.0 to 1.0
        std::string failure_mode;    // If failed, specific failure mode
        std::string corrective_action; // Recommended action
        std::chrono::steady_clock::time_point test_time;
        double execution_time_ms;
        std::unordered_map<std::string, double> test_metrics;
        bool safety_critical;        // True if failure affects safety
        
        BITTestResult() : passed(true), confidence_level(1.0), 
                         execution_time_ms(0.0), safety_critical(false) {}
    };
    
    /**
     * @brief BIT configuration per sensor type
     */
    struct BITConfiguration {
        std::string sensor_type;
        std::vector<BITTestType> post_tests;      // Power-on tests
        std::vector<BITTestType> cbit_tests;      // Continuous tests
        std::vector<BITTestType> ibit_tests;      // Initiated tests
        std::vector<BITTestType> mbit_tests;      // Maintenance tests
        std::chrono::milliseconds cbit_interval;   // How often to run CBIT
        std::chrono::milliseconds post_timeout;     // Max time for POST
        double failure_threshold;                   // Threshold for failure detection
        bool critical_sensor;                      // True if sensor is critical
        int max_consecutive_failures;              // Before declaring hard fault
        
        BITConfiguration() : cbit_interval(1000), post_timeout(5000), 
                           failure_threshold(0.95), critical_sensor(false),
                           max_consecutive_failures(3) {}
    };
    
    /**
     * @brief Comprehensive BIT status for a sensor
     */
    struct SensorBITStatus {
        std::string sensor_id;
        bool post_passed;                          // POST result
        bool cbit_active;                          // CBIT running
        bool has_active_faults;                    // Current faults
        int consecutive_failures;                  // Failure count
        std::chrono::steady_clock::time_point last_test_time;
        std::unordered_map<BITTestType, BITTestResult> latest_results;
        std::vector<BITTestResult> fault_history; // Recent faults
        double overall_health_score;               // 0.0 to 1.0
        bool maintenance_required;                 // Needs maintenance
        std::string operational_status;            // Human readable status
    };
    
    /**
     * @brief BIT fault isolation data
     */
    struct FaultIsolationData {
        std::string sensor_id;
        std::vector<std::string> suspected_components;
        double isolation_confidence;               // 0.0 to 1.0
        std::string primary_failure_mode;
        std::vector<std::string> secondary_failure_modes;
        std::string recommended_action;
        bool line_replaceable_unit;               // Can be replaced on line
        std::string maintenance_code;             // For maintenance crew
    };
    
    SensorBITFramework();
    ~SensorBITFramework();
    
    /**
     * @brief Initialize the BIT framework
     * @param sensor_interface Sensor interface reference
     * @return Status code
     */
    StatusCode initialize(std::shared_ptr<SensorInterface> sensor_interface);
    
    /**
     * @brief Configure BIT for a specific sensor type
     * @param config BIT configuration
     * @return Status code
     */
    StatusCode configureSensorBIT(const BITConfiguration& config);
    
    /**
     * @brief Execute power-on self-test for all sensors
     * @param timeout_ms Maximum time for POST
     * @return Overall POST result
     */
    StatusCode executePowerOnSelfTest(std::chrono::milliseconds timeout_ms);
    
    /**
     * @brief Start continuous built-in testing
     * @return Status code
     */
    StatusCode startContinuousBIT();
    
    /**
     * @brief Stop continuous built-in testing
     */
    void stopContinuousBIT();
    
    /**
     * @brief Execute initiated BIT on demand
     * @param sensor_id Specific sensor or empty for all
     * @return Test results
     */
    std::vector<BITTestResult> executeInitiatedBIT(const std::string& sensor_id = "");
    
    /**
     * @brief Execute maintenance BIT
     * @param comprehensive Full test suite if true
     * @return Test results with maintenance codes
     */
    std::vector<BITTestResult> executeMaintenanceBIT(bool comprehensive = true);
    
    /**
     * @brief Execute preflight BIT checks
     * @return Status code (OK if ready for flight)
     */
    StatusCode executePreflightBIT();
    
    /**
     * @brief Get BIT status for a sensor
     * @param sensor_id Sensor identifier
     * @return Current BIT status
     */
    SensorBITStatus getSensorBITStatus(const std::string& sensor_id) const;
    
    /**
     * @brief Get all sensors with active faults
     * @return Map of sensor IDs to fault data
     */
    std::unordered_map<std::string, std::vector<BITTestResult>> getActiveFaults() const;
    
    /**
     * @brief Perform fault isolation analysis
     * @param sensor_id Sensor with fault
     * @return Fault isolation data
     */
    FaultIsolationData performFaultIsolation(const std::string& sensor_id) const;
    
    /**
     * @brief Get BIT coverage metrics for certification
     * @return Coverage percentages by test type
     */
    std::unordered_map<std::string, double> getBITCoverageMetrics() const;
    
    /**
     * @brief Register custom BIT test
     * @param test_name Unique test name
     * @param test_function Test implementation
     */
    void registerCustomBITTest(const std::string& test_name,
                              std::function<BITTestResult(const std::string&)> test_function);
    
    /**
     * @brief Set fault detection callback
     * @param callback Function called on fault detection
     */
    void setFaultDetectionCallback(
        std::function<void(const std::string&, const BITTestResult&)> callback);
    
    /**
     * @brief Get maintenance report
     * @return Detailed maintenance information
     */
    std::string generateMaintenanceReport() const;
    
    /**
     * @brief Check if minimum BIT requirements are met
     * @return True if all critical BIT tests pass
     */
    bool meetsMinimumBITRequirements() const;
    
private:
    /**
     * @brief Execute a specific BIT test
     */
    BITTestResult executeBITTest(const std::string& sensor_id, BITTestType test_type);
    
    /**
     * @brief CBIT execution thread
     */
    void continuousBITThread();
    
    /**
     * @brief Update sensor health score
     */
    void updateSensorHealthScore(const std::string& sensor_id);
    
    /**
     * @brief Analyze test results for patterns
     */
    void analyzeTestPatterns(const std::string& sensor_id);
    
    /**
     * @brief Hardware-specific test implementations
     */
    BITTestResult executeConnectivityTest(const std::string& sensor_id);
    BITTestResult executePowerSupplyTest(const std::string& sensor_id);
    BITTestResult executeTemperatureTest(const std::string& sensor_id);
    BITTestResult executeCommunicationTest(const std::string& sensor_id);
    BITTestResult executeMemoryTest(const std::string& sensor_id);
    
    /**
     * @brief Data validation test implementations
     */
    BITTestResult executeRangeTest(const std::string& sensor_id);
    BITTestResult executeRateTest(const std::string& sensor_id);
    BITTestResult executeNoiseTest(const std::string& sensor_id);
    BITTestResult executeDriftTest(const std::string& sensor_id);
    BITTestResult executeStuckValueTest(const std::string& sensor_id);
    
    /**
     * @brief Timing test implementations
     */
    BITTestResult executeLatencyTest(const std::string& sensor_id);
    BITTestResult executeUpdateRateTest(const std::string& sensor_id);
    BITTestResult executeTimeSyncTest(const std::string& sensor_id);

    /**
     * @brief Update BIT coverage metrics
     */
    void updateCoverageMetrics();

    /**
     * @brief Configure default BIT tests
     */
    void configureDefaultBITTests();
    
    /**
     * @brief Redundancy test implementations
     */
    BITTestResult executeCrossChannelTest(const std::string& sensor_id);
    BITTestResult executeVotingIntegrityTest(const std::string& sensor_id);
    BITTestResult executeFailoverTest(const std::string& sensor_id);
    
    /**
     * @brief Analytical test implementations
     */
    BITTestResult executeAnalyticalComparison(const std::string& sensor_id);
    BITTestResult executeResidualTest(const std::string& sensor_id);
    BITTestResult executeCovarianceTest(const std::string& sensor_id);
    
    /**
     * @brief System integration test implementations
     */
    BITTestResult executeEndToEndTest(const std::string& sensor_id);
    BITTestResult executeLoopBackTest(const std::string& sensor_id);
    BITTestResult executeReferenceSignalTest(const std::string& sensor_id);
    
    // Core components
    std::shared_ptr<SensorInterface> sensor_interface_;
    std::shared_ptr<SensorPeriodicBIT> periodic_bit_;
    
    // Configuration
    std::unordered_map<std::string, BITConfiguration> bit_configurations_;
    
    // Status tracking
    std::unordered_map<std::string, SensorBITStatus> sensor_bit_status_;
    std::unordered_map<std::string, std::vector<BITTestResult>> test_history_;
    
    // Custom tests
    std::unordered_map<std::string, std::function<BITTestResult(const std::string&)>> custom_tests_;
    
    // CBIT management
    std::unique_ptr<std::thread> cbit_thread_;
    std::atomic<bool> cbit_active_;
    std::atomic<bool> stop_requested_;
    
    // Callbacks
    std::function<void(const std::string&, const BITTestResult&)> fault_callback_;
    
    // Performance tracking
    std::unordered_map<std::string, double> coverage_metrics_;
    std::chrono::steady_clock::time_point framework_start_time_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Constants
    static constexpr size_t MAX_FAULT_HISTORY = 100;
    static constexpr double HEALTH_SCORE_THRESHOLD = 0.8;
    static constexpr std::chrono::milliseconds DEFAULT_CBIT_INTERVAL{1000};
};

} // namespace ap

#endif // SENSOR_BIT_FRAMEWORK_H