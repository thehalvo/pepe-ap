#ifndef SENSOR_POWER_ON_SELF_TEST_H
#define SENSOR_POWER_ON_SELF_TEST_H

#include "ap_types.h"
#include <chrono>
#include <vector>
#include <functional>
#include <map>
#include <mutex>

namespace ap {

// Forward declarations to break circular dependency
class Sensor;
class SensorInterface;
class AirDataSensor;
class InertialSensor;

/**
 * @brief Power-On Self-Test (POST) sequence for sensor interfaces
 * 
 * Implements comprehensive startup testing per DO-178C Section 3.3 requirements
 * to ensure sensor functionality before entering operational mode.
 * 
 * DAL: B (hazardous failure condition)
 */
class SensorPowerOnSelfTest {
public:
    /**
     * @brief POST test types
     */
    enum class TestType {
        COMMUNICATION_TEST,      // Verify sensor communication
        CONFIGURATION_TEST,      // Verify sensor configuration
        RANGE_TEST,             // Test sensor output ranges
        NOISE_TEST,             // Check sensor noise levels
        RESPONSE_TEST,          // Test sensor response time
        CALIBRATION_CHECK,      // Verify calibration data
        CROSS_CHECK_TEST,       // Cross-check redundant sensors
        HARDWARE_STATUS_TEST,   // Check hardware status registers
        POWER_SUPPLY_TEST,      // Verify power supply voltages
        TEMPERATURE_TEST        // Check operating temperature
    };
    
    /**
     * @brief Test result status
     */
    enum class TestStatus {
        NOT_RUN,
        RUNNING,
        PASSED,
        FAILED,
        SKIPPED,
        WARNING
    };
    
    /**
     * @brief Individual test result
     */
    struct TestResult {
        TestType test_type;
        TestStatus status;
        std::string test_name;
        std::string failure_reason;
        double execution_time_ms;
        std::chrono::steady_clock::time_point timestamp;
        std::map<std::string, double> measurements;  // Test-specific measurements
    };
    
    /**
     * @brief Overall POST result
     */
    struct POSTResult {
        bool overall_pass;
        int tests_run;
        int tests_passed;
        int tests_failed;
        int tests_skipped;
        int tests_warning;
        double total_execution_time_ms;
        std::vector<TestResult> test_results;
        std::chrono::steady_clock::time_point start_time;
        std::chrono::steady_clock::time_point end_time;
        
        POSTResult() : overall_pass(false), tests_run(0), tests_passed(0),
                      tests_failed(0), tests_skipped(0), tests_warning(0),
                      total_execution_time_ms(0.0) {}
    };
    
    /**
     * @brief POST sequence configuration
     */
    struct POSTConfiguration {
        bool enable_communication_test = true;
        bool enable_configuration_test = true;
        bool enable_range_test = true;
        bool enable_noise_test = true;
        bool enable_response_test = true;
        bool enable_calibration_check = true;
        bool enable_cross_check_test = true;
        bool enable_hardware_status_test = true;
        bool enable_power_supply_test = true;
        bool enable_temperature_test = true;
        
        double max_total_time_ms = 5000.0;      // Max 5 seconds for complete POST
        double communication_timeout_ms = 100.0; // 100ms communication timeout
        double response_time_threshold_ms = 50.0; // 50ms max sensor response time
        
        // Test-specific thresholds
        double max_noise_level = 0.1;           // Maximum acceptable noise (sensor-specific units)
        double min_power_supply_voltage = 4.75; // Minimum 5V supply voltage
        double max_power_supply_voltage = 5.25; // Maximum 5V supply voltage
        double min_operating_temp_c = -40.0;    // Minimum operating temperature
        double max_operating_temp_c = 85.0;     // Maximum operating temperature
    };
    
    SensorPowerOnSelfTest();
    ~SensorPowerOnSelfTest() = default;
    
    /**
     * @brief Set POST configuration
     * @param config POST configuration parameters
     */
    void setConfiguration(const POSTConfiguration& config);
    
    /**
     * @brief Execute complete POST sequence for all sensors
     * @param sensor_interface Sensor interface to test
     * @return Complete POST results
     */
    POSTResult executePOST(SensorInterface& sensor_interface);
    
    /**
     * @brief Execute POST for specific sensor type
     * @param sensor Sensor to test
     * @return POST results for this sensor
     */
    POSTResult executeSensorPOST(Sensor& sensor);
    
    /**
     * @brief Register custom test for specific sensor type
     * @param sensor_type Sensor type name
     * @param test_type Test type
     * @param test_function Custom test function
     */
    void registerCustomTest(const std::string& sensor_type,
                           TestType test_type,
                           std::function<TestResult(Sensor&)> test_function);
    
    /**
     * @brief Get last POST results
     * @return Last POST execution results
     */
    POSTResult getLastPOSTResults() const;
    
    /**
     * @brief Check if POST passed for all critical sensors
     * @return true if all critical sensors passed POST
     */
    bool allCriticalSensorsPassed() const;
    
    /**
     * @brief Generate POST report for certification
     * @return Formatted POST report string
     */
    std::string generatePOSTReport() const;
    
private:
    /**
     * @brief Execute communication test
     * @param sensor Sensor to test
     * @return Test result
     */
    TestResult executeCommunicationTest(Sensor& sensor);
    
    /**
     * @brief Execute configuration verification test
     * @param sensor Sensor to test
     * @return Test result
     */
    TestResult executeConfigurationTest(Sensor& sensor);
    
    /**
     * @brief Execute range test
     * @param sensor Sensor to test
     * @return Test result
     */
    TestResult executeRangeTest(Sensor& sensor);
    
    /**
     * @brief Execute noise level test
     * @param sensor Sensor to test
     * @return Test result
     */
    TestResult executeNoiseTest(Sensor& sensor);
    
    /**
     * @brief Execute response time test
     * @param sensor Sensor to test
     * @return Test result
     */
    TestResult executeResponseTest(Sensor& sensor,
                                   double response_time_ms,
                                   bool communication_passed);
    
    /**
     * @brief Execute calibration verification
     * @param sensor Sensor to test
     * @return Test result
     */
    TestResult executeCalibrationCheck(Sensor& sensor);
    
    /**
     * @brief Execute cross-check test for redundant sensors
     * @param primary_sensor Primary sensor
     * @param secondary_sensor Secondary sensor
     * @return Test result
     */
    TestResult executeCrossCheckTest(Sensor& primary_sensor, Sensor& secondary_sensor);
    
    /**
     * @brief Execute hardware status test
     * @param sensor Sensor to test
     * @return Test result
     */
    TestResult executeHardwareStatusTest(Sensor& sensor);
    
    /**
     * @brief Execute power supply test
     * @param sensor Sensor to test
     * @return Test result
     */
    TestResult executePowerSupplyTest(Sensor& sensor);
    
    /**
     * @brief Execute temperature test
     * @param sensor Sensor to test
     * @return Test result
     */
    TestResult executeTemperatureTest(Sensor& sensor);
    
    /**
     * @brief Test air data sensor specific functionality
     * @param sensor Air data sensor to test
     * @return Test results
     */
    std::vector<TestResult> testAirDataSensor(AirDataSensor& sensor);
    
    /**
     * @brief Test inertial sensor specific functionality
     * @param sensor Inertial sensor to test
     * @return Test results
     */
    std::vector<TestResult> testInertialSensor(InertialSensor& sensor);
    
    /**
     * @brief Measure execution time of a test
     * @param test_function Test function to execute
     * @return Execution time in milliseconds
     */
    template<typename Func>
    double measureExecutionTime(Func test_function);
    
    // Configuration
    POSTConfiguration config_;
    
    // Test results storage
    POSTResult last_post_result_;
    std::map<std::string, POSTResult> sensor_post_results_;
    
    // Custom test registry
    std::map<std::string, std::map<TestType, std::function<TestResult(Sensor&)>>> custom_tests_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Test execution tracking
    std::chrono::steady_clock::time_point test_start_time_;
    bool post_in_progress_;
};

} // namespace ap

#endif // SENSOR_POWER_ON_SELF_TEST_H
