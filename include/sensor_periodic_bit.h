#ifndef SENSOR_PERIODIC_BIT_H
#define SENSOR_PERIODIC_BIT_H

#include "ap_types.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <thread>
#include <atomic>
#include <string>
#include <unordered_map>
#include <vector>
#include <functional>

namespace ap {

class SensorInterface;

/**
 * @brief Periodic Built-In Test (BIT) manager for sensors
 * 
 * Implements continuous health monitoring and periodic self-tests
 * during operation per DO-178C Section 3.1 and 3.3 requirements.
 * 
 * DAL: B (hazardous failure condition)
 */
class SensorPeriodicBIT {
public:
    /**
     * @brief Types of periodic tests
     */
    enum class PeriodicTestType {
        CONNECTIVITY_CHECK,      // Verify sensor communication
        DATA_VALIDITY_CHECK,     // Check data format and checksums
        RANGE_VERIFICATION,      // Verify sensor readings within bounds
        NOISE_ANALYSIS,          // Analyze signal noise levels
        DRIFT_DETECTION,         // Detect sensor drift over time
        CROSS_CORRELATION,       // Compare with redundant sensors
        RESPONSE_TIME_CHECK,     // Verify sensor response timing
        CALIBRATION_CHECK,       // Check calibration status
        TEMPERATURE_COMPENSATION, // Verify temp compensation working
        POWER_CONSUMPTION        // Monitor sensor power draw
    };
    
    /**
     * @brief Test result structure
     */
    struct TestResult {
        PeriodicTestType test_type;
        bool passed;
        std::string sensor_id;
        std::string details;
        double test_duration_ms;
        std::chrono::steady_clock::time_point test_time;
        double confidence_score;     // 0.0 to 1.0
        
        TestResult() : passed(true), test_duration_ms(0.0), confidence_score(1.0) {}
    };
    
    /**
     * @brief Test schedule configuration
     */
    struct TestSchedule {
        PeriodicTestType test_type;
        std::chrono::milliseconds interval;
        bool enabled;
        int priority;                // Higher priority tests run first
        bool run_in_flight;          // Can run during flight
        bool run_on_ground;          // Can run on ground
        std::chrono::steady_clock::time_point last_run;
        std::chrono::steady_clock::time_point next_scheduled;
    };
    
    /**
     * @brief Sensor health status from periodic tests
     */
    struct SensorHealthStatus {
        std::string sensor_id;
        bool is_healthy;
        double health_score;         // 0.0 to 1.0 overall health
        std::unordered_map<PeriodicTestType, TestResult> latest_test_results;
        std::chrono::steady_clock::time_point last_test_time;
        int consecutive_failures;
        int total_tests_run;
        int total_tests_passed;
        double availability_percentage;
    };
    
    /**
     * @brief BIT system performance metrics
     */
    struct BITPerformanceMetrics {
        int total_tests_executed;
        int total_tests_passed;
        int total_tests_failed;
        double average_test_duration_ms;
        double max_test_duration_ms;
        std::unordered_map<PeriodicTestType, int> tests_by_type;
        std::unordered_map<std::string, int> failures_by_sensor;
        double system_availability;
        std::chrono::steady_clock::time_point metrics_start_time;
    };
    
    SensorPeriodicBIT();
    ~SensorPeriodicBIT();
    
    /**
     * @brief Initialize the periodic BIT system
     * @param sensor_interface Reference to sensor interface
     * @return Status code
     */
    StatusCode initialize(std::shared_ptr<SensorInterface> sensor_interface);
    
    /**
     * @brief Start periodic testing
     * @return Status code
     */
    StatusCode startPeriodicTesting();

    /**
     * @brief Check whether periodic testing is active
     * @return true while the periodic test worker is running
     */
    bool isPeriodicTestingActive() const noexcept;
    
    /**
     * @brief Stop periodic testing
     */
    void stopPeriodicTesting();
    
    /**
     * @brief Configure test schedule for a test type
     * @param schedule Test schedule configuration
     * @return Status code
     */
    StatusCode configureTestSchedule(const TestSchedule& schedule);
    
    /**
     * @brief Run a specific test immediately
     * @param test_type Type of test to run
     * @param sensor_id Specific sensor ID (empty for all sensors)
     * @return Test results
     */
    std::vector<TestResult> runTestNow(PeriodicTestType test_type, 
                                      const std::string& sensor_id = "");
    
    /**
     * @brief Get health status for a sensor
     * @param sensor_id Sensor identifier
     * @return Current health status
     */
    SensorHealthStatus getSensorHealthStatus(const std::string& sensor_id) const;
    
    /**
     * @brief Get overall system health
     * @return Map of sensor IDs to health status
     */
    std::unordered_map<std::string, SensorHealthStatus> getAllSensorHealth() const;
    
    /**
     * @brief Get BIT performance metrics
     * @return Current performance metrics
     */
    BITPerformanceMetrics getPerformanceMetrics() const;
    
    /**
     * @brief Register custom test function
     * @param test_name Name of custom test
     * @param test_function Test implementation
     */
    void registerCustomTest(const std::string& test_name,
                           std::function<TestResult(const SensorData&)> test_function);
    
    /**
     * @brief Set test enabled/disabled
     * @param test_type Test to configure
     * @param enabled true to enable
     */
    void setTestEnabled(PeriodicTestType test_type, bool enabled);
    
    /**
     * @brief Get test history for a sensor
     * @param sensor_id Sensor identifier
     * @param max_results Maximum results to return
     * @return Vector of test results
     */
    std::vector<TestResult> getTestHistory(const std::string& sensor_id, 
                                          size_t max_results = 100) const;
    
    /**
     * @brief Clear test history for a sensor
     * @param sensor_id Sensor identifier
     */
    void clearTestHistory(const std::string& sensor_id);
    
    /**
     * @brief Check if any critical tests are failing
     * @return true if any critical test is failing
     */
    bool hasActiveFaults() const;
    
    /**
     * @brief Get list of sensors with active faults
     * @return Vector of sensor IDs with faults
     */
    std::vector<std::string> getSensorsWithFaults() const;
    
private:
    /**
     * @brief Main test execution thread function
     */
    void testExecutionThread();
    
    /**
     * @brief Execute scheduled tests
     */
    void executeScheduledTests();
    void recordConnectivityResult(const TestResult& result);
    
    /**
     * @brief Run connectivity check
     */
    std::vector<TestResult> runConnectivityChecks(const std::string& sensor_id);
    
    /**
     * @brief Run data validity check
     */
    TestResult runDataValidityCheck(const std::string& sensor_id, const SensorData& data);
    
    /**
     * @brief Run range verification
     */
    TestResult runRangeVerification(const std::string& sensor_id, const SensorData& data);
    
    /**
     * @brief Run noise analysis
     */
    TestResult runNoiseAnalysis(const std::string& sensor_id, const SensorData& data);
    
    /**
     * @brief Run drift detection
     */
    TestResult runDriftDetection(const std::string& sensor_id, const SensorData& data);
    
    /**
     * @brief Run cross-correlation check
     */
    TestResult runCrossCorrelation(const std::string& sensor_id, const SensorData& data);
    
    /**
     * @brief Run response time check
     */
    TestResult runResponseTimeCheck(const std::string& sensor_id);
    
    /**
     * @brief Run calibration check
     */
    TestResult runCalibrationCheck(const std::string& sensor_id, const SensorData& data);
    
    /**
     * @brief Update sensor health based on test result
     */
    void updateSensorHealth(const std::string& sensor_id, const TestResult& result);
    
    /**
     * @brief Calculate overall health score
     */
    double calculateHealthScore(const SensorHealthStatus& status) const;
    
    /**
     * @brief Check if test should run based on schedule
     */
    bool shouldRunTest(const TestSchedule& schedule) const;
    
    /**
     * @brief Get next scheduled test
     */
    std::optional<std::pair<PeriodicTestType, TestSchedule>> getNextScheduledTest();
    
    // Sensor interface reference
    std::shared_ptr<SensorInterface> sensor_interface_;
    
    // Test schedules
    std::unordered_map<PeriodicTestType, TestSchedule> test_schedules_;
    
    // Sensor health tracking
    std::unordered_map<std::string, SensorHealthStatus> sensor_health_;
    
    // Test history
    std::unordered_map<std::string, std::vector<TestResult>> test_history_;
    
    // Custom test functions
    std::unordered_map<std::string, std::function<TestResult(const SensorData&)>> custom_tests_;
    
    // Performance metrics
    mutable BITPerformanceMetrics performance_metrics_;
    
    // Thread management
    std::unique_ptr<std::thread> test_thread_;
    std::atomic<bool> testing_active_;
    std::atomic<bool> stop_requested_;
    std::mutex lifecycle_mutex_;
    
    // Historical data for drift/noise analysis
    struct SensorHistoricalData {
        std::vector<double> recent_values;
        double baseline_value;
        double baseline_noise_level;
        std::chrono::steady_clock::time_point baseline_time;
    };
    std::unordered_map<std::string, SensorHistoricalData> historical_data_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Configuration
    static constexpr size_t MAX_HISTORY_SIZE = 1000;
    static constexpr size_t HISTORICAL_WINDOW_SIZE = 100;
    static constexpr double DRIFT_THRESHOLD_PERCENT = 5.0;
    static constexpr double NOISE_THRESHOLD_MULTIPLIER = 2.0;
};

} // namespace ap

#endif // SENSOR_PERIODIC_BIT_H
