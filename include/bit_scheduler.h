#ifndef BIT_SCHEDULER_H
#define BIT_SCHEDULER_H

#include "ap_types.h"
#include "sensor_interface.h"
#include "flight_control_computer.h"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <set>
#include <thread>
#include <vector>
#include <map>

namespace ap {

/**
 * @brief Built-In Test (BIT) Scheduler
 * 
 * Manages scheduling and execution of formal built-in tests for
 * sensor data validity and hardware status monitoring per DO-178C requirements.
 * 
 * DAL: B (hazardous failure condition)
 */
class BITScheduler {
public:
    enum class BITScheduleType {
        POWER_ON_SELF_TEST,    // Execute at system startup
        PERIODIC_CONTINUOUS,   // Execute at regular intervals during operation
        INITIATED_MAINTENANCE, // Execute on demand for maintenance
        FAULT_TRIGGERED       // Execute when faults are detected
    };

    struct BITScheduleConfig {
        BITScheduleType type;
        std::chrono::milliseconds interval;  // For periodic tests
        bool enabled;
        int priority;  // 1 = highest, 10 = lowest
        std::string description;

        BITScheduleConfig()
            : type(BITScheduleType::PERIODIC_CONTINUOUS)
            , interval(std::chrono::milliseconds(0))
            , enabled(false)
            , priority(10)
            , description() {}

        BITScheduleConfig(BITScheduleType t, std::chrono::milliseconds i, bool en, int pri, const std::string& desc)
            : type(t), interval(i), enabled(en), priority(pri), description(desc) {}
    };

    struct BITExecutionRecord {
        BITScheduleType test_type;
        std::chrono::steady_clock::time_point start_time;
        std::chrono::steady_clock::time_point end_time;
        BITResult result;
        std::string component_name;
        std::string error_message;
        double execution_duration_ms;
        
        BITExecutionRecord() : result(BITResult::NOT_EXECUTED), execution_duration_ms(0.0) {}
    };

    /**
     * @brief Get singleton instance
     * @return Reference to the BITScheduler instance
     */
    static BITScheduler& getInstance() {
        static BITScheduler instance;
        return instance;
    }

    /**
     * @brief Destructor
     */
    ~BITScheduler();

private:
    /**
     * @brief Constructor (private for singleton)
     */
    BITScheduler();

public:
    
    /**
     * @brief Initialize the BIT scheduler
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Start the BIT scheduler
     * @return Status code indicating success or failure
     */
    StatusCode start();
    
    /**
     * @brief Stop the BIT scheduler
     * @return Status code indicating success or failure
     */
    StatusCode stop();

    StatusCode startForFlightControlComputer(FlightControlComputer* fcc);

    StatusCode stopForFlightControlComputer(FlightControlComputer* fcc);

    bool isRunning() const;
    
    /**
     * @brief Register a sensor interface for BIT testing
     * @param sensor_interface Pointer to sensor interface
     * @return Status code indicating success or failure
     */
    StatusCode registerSensorInterface(std::shared_ptr<SensorInterface> sensor_interface);
    
    /**
     * @brief Register a flight control computer for BIT testing
     * @param fcc Pointer to flight control computer
     * @return Status code indicating success or failure
     */
    StatusCode registerFlightControlComputer(std::shared_ptr<FlightControlComputer> fcc);

    StatusCode unregisterFlightControlComputer(FlightControlComputer* fcc);
    
    /**
     * @brief Execute power-on self-test for all registered components
     * @return Overall test result
     */
    BITResult executePowerOnSelfTest();
    
    /**
     * @brief Execute periodic continuous tests
     * @return Overall test result
     */
    BITResult executePeriodicTests();
    BITResult executeStartupChecks(FlightControlComputer& starting);
    
    /**
     * @brief Execute maintenance-initiated tests
     * @param component_name Optional specific component to test
     * @return Overall test result
     */
    BITResult executeMaintenanceTests(const std::string& component_name = "");
    
    /**
     * @brief Execute fault-triggered tests
     * @param fault_component Component that triggered the fault
     * @return Overall test result
     */
    BITResult executeFaultTriggeredTests(const std::string& fault_component);
    
    /**
     * @brief Configure BIT schedule for a specific test type
     * @param config Schedule configuration
     * @return Status code indicating success or failure
     */
    StatusCode configureBITSchedule(const BITScheduleConfig& config);
    
    /**
     * @brief Enable or disable a specific BIT test type
     * @param type BIT test type to enable/disable
     * @param enabled True to enable, false to disable
     * @return Status code indicating success or failure
     */
    StatusCode enableBITTest(BITScheduleType type, bool enabled);
    
    /**
     * @brief Get BIT execution history
     * @param max_records Maximum number of records to return (0 = all)
     * @return Vector of execution records
     */
    std::vector<BITExecutionRecord> getBITHistory(size_t max_records = 100) const;
    
    /**
     * @brief Get current BIT status
     * @return True if all recent BIT tests passed
     */
    bool getBITStatus() const;
    
    /**
     * @brief Get BIT statistics
     * @return Map of test type to pass/fail counts
     */
    std::map<BITScheduleType, std::pair<int, int>> getBITStatistics() const;

private:
    /**
     * @brief Main BIT scheduler thread function
     */
    void schedulerThread();

    BITResult executeScheduledPeriodicTests();

    BITResult executePeriodicTestsInternal(
        bool active_only, const FlightControlComputer* starting = nullptr);
    
    /**
     * @brief Check if it's time to run periodic tests
     * @return True if periodic tests should be executed
     */
    bool shouldRunPeriodicTests() const;

    std::chrono::milliseconds getSchedulerWaitTime() const;
    
    /**
     * @brief Execute BIT test for sensor interface
     * @param sensor_interface Sensor interface to test
     * @param test_type Type of test to execute
     * @return Test result
     */
    BITResult executeSensorBIT(std::shared_ptr<SensorInterface> sensor_interface, BITScheduleType test_type);
    
    /**
     * @brief Execute BIT test for flight control computer
     * @param fcc Flight control computer to test
     * @param test_type Type of test to execute
     * @return Test result
     */
    BITResult executeFCCBIT(std::shared_ptr<FlightControlComputer> fcc, BITScheduleType test_type);
    
    /**
     * @brief Record BIT execution result
     * @param record Execution record to store
     */
    void recordBITExecution(const BITExecutionRecord& record);

    void updateBITStatistics(BITScheduleType type, BITResult result);
    
    /**
     * @brief Get schedule configuration for test type
     * @param type BIT test type
     * @return Schedule configuration
     */
    BITScheduleConfig getScheduleConfig(BITScheduleType type) const;

    // Scheduler state
    std::atomic<bool> running_;
    std::atomic<bool> initialized_;
    
    // Registered components
    std::vector<std::shared_ptr<SensorInterface>> sensor_interfaces_;
    std::vector<std::shared_ptr<FlightControlComputer>> flight_control_computers_;
    
    // Scheduling configuration
    std::map<BITScheduleType, BITScheduleConfig> schedule_configs_;
    
    // Execution tracking
    std::vector<BITExecutionRecord> execution_history_;
    std::chrono::steady_clock::time_point last_periodic_test_;
    std::chrono::steady_clock::time_point last_post_execution_;
    
    // Statistics
    std::map<BITScheduleType, std::pair<int, int>> bit_statistics_; // pass_count, fail_count
    
    // Thread management
    std::unique_ptr<std::thread> scheduler_thread_;
    mutable std::mutex scheduler_mutex_;
    std::condition_variable scheduler_condition_;
    std::recursive_mutex execution_mutex_;
    bool explicit_start_{false};
    std::set<FlightControlComputer*> active_flight_control_computers_;
    
    // Configuration constants
    static constexpr std::chrono::milliseconds DEFAULT_PERIODIC_INTERVAL{30000}; // 30 seconds
    static constexpr std::chrono::milliseconds SCHEDULER_CYCLE_TIME{1000}; // 1 second
    static constexpr size_t MAX_HISTORY_RECORDS{1000};
};

// Helper function to convert BITScheduleType to string
std::string bitScheduleTypeToString(BITScheduler::BITScheduleType type);

} // namespace ap

#endif // BIT_SCHEDULER_H
