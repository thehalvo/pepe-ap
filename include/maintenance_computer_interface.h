#ifndef MAINTENANCE_COMPUTER_INTERFACE_H
#define MAINTENANCE_COMPUTER_INTERFACE_H

#include "ap_types.h"
#include "error_management.h"
#include "arinc_429_interface.h"
#include "arinc_629_interface.h"
#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <mutex>
#include <functional>
#include <queue>

namespace ap {

/**
 * @brief Maintenance message types per ARINC 624
 */
enum class MaintenanceMessageType {
    FAULT_MESSAGE,           // Active fault indication
    FAULT_HISTORY,          // Historical fault data
    SYSTEM_STATUS,          // Current system status
    PERFORMANCE_DATA,       // Performance metrics
    CONFIGURATION_DATA,     // System configuration
    TEST_RESULT,           // Built-in test results
    LIFE_CYCLE_DATA,       // Component life cycle info
    SOFTWARE_VERSION,       // Software version info
    DIAGNOSTIC_DATA        // Detailed diagnostic data
};

/**
 * @brief Maintenance message priority levels
 */
enum class MaintenancePriority {
    ROUTINE,               // Routine maintenance item
    ADVISORY,              // Advisory for next maintenance
    URGENT,                // Requires attention at next stop
    IMMEDIATE              // Requires immediate attention
};

/**
 * @brief Fault classification per ATA chapter
 */
enum class FaultClassification {
    NO_DISPATCH_IMPACT,    // Can dispatch with fault
    MEL_ITEM,              // Minimum Equipment List item
    GO_IF_ITEM,            // Ground Operations IF item  
    NO_GO_ITEM             // Cannot dispatch with fault
};

/**
 * @brief Maintenance computer message structure
 */
struct MaintenanceMessage {
    std::string message_id;             // Unique message identifier
    MaintenanceMessageType type;        // Message type
    MaintenancePriority priority;       // Message priority
    TimePoint timestamp;                // When fault occurred
    std::string ata_chapter;            // ATA chapter (e.g., "22" for autopilot)
    std::string fault_code;             // Specific fault code
    std::string description;            // Human-readable description
    FaultClassification classification; // Dispatch impact
    std::string corrective_action;      // Recommended action
    std::vector<std::string> affected_systems; // Systems affected
    std::map<std::string, std::string> parameters; // Additional parameters
    bool active;                        // Whether fault is currently active
    uint32_t occurrence_count;          // Number of occurrences
    TimePoint first_occurrence;         // First time seen
    TimePoint last_occurrence;          // Most recent occurrence
};

/**
 * @brief System health snapshot
 */
struct SystemHealthSnapshot {
    TimePoint timestamp;
    std::string system_id;
    bool operational;
    double health_score;                // 0.0 to 1.0
    std::map<std::string, double> vital_parameters;
    std::vector<std::string> active_faults;
    std::map<std::string, uint64_t> counters;
    double cpu_utilization;
    double memory_utilization;
    double temperature_celsius;
    uint64_t operating_hours;
    uint64_t power_cycles;
};

/**
 * @brief Diagnostic test definition
 */
struct DiagnosticTest {
    std::string test_id;
    std::string test_name;
    std::string description;
    std::chrono::seconds estimated_duration;
    bool requires_ground_mode;
    bool interruptible;
    std::vector<std::string> prerequisites;
    std::function<StatusCode()> test_function;
};

/**
 * @brief Maintenance computer interface configuration
 */
struct MaintenanceComputerConfig {
    // Communication settings
    std::string bus_type = "ARINC_629";    // ARINC_429 or ARINC_629
    avionics::ARINC429Label status_label{static_cast<avionics::ARINC429Label>(280)};
    avionics::ARINC429Label fault_label{static_cast<avionics::ARINC429Label>(281)};
    
    // Performance settings
    std::chrono::milliseconds status_update_interval{1000}; // 1 second
    std::chrono::milliseconds fault_scan_interval{100};     // 100ms
    size_t max_fault_history{1000};                        // Max faults to store
    size_t max_message_queue{100};                         // Max queued messages
    
    // Diagnostic settings
    bool enable_continuous_monitoring = true;
    bool enable_predictive_maintenance = true;
    bool enable_trend_analysis = true;
    
    // Data retention
    std::chrono::hours fault_retention_period{720};        // 30 days
    std::chrono::hours performance_retention_period{168};  // 7 days
};

/**
 * @brief Maintenance Computer System interface
 * 
 * Provides interface to aircraft Central Maintenance Computer (CMC)
 * for diagnostic data, fault reporting, and maintenance functions
 * per ARINC 624 standard.
 * 
 * DAL: C (major failure condition)
 */
class MaintenanceComputerInterface {
public:
    virtual ~MaintenanceComputerInterface() = default;
    
    /**
     * @brief Initialize the maintenance interface
     * @param config Configuration parameters
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize(const MaintenanceComputerConfig& config) = 0;
    
    /**
     * @brief Shutdown the interface
     * @return Status code indicating success or failure
     */
    virtual StatusCode shutdown() = 0;
    
    /**
     * @brief Report a fault to the maintenance computer
     * @param fault Fault message to report
     * @return Status code indicating success or failure
     */
    virtual StatusCode reportFault(const MaintenanceMessage& fault) = 0;
    
    /**
     * @brief Clear a fault
     * @param fault_code Fault code to clear
     * @return Status code indicating success or failure
     */
    virtual StatusCode clearFault(const std::string& fault_code) = 0;
    
    /**
     * @brief Update system health status
     * @param snapshot Current system health snapshot
     * @return Status code indicating success or failure
     */
    virtual StatusCode updateSystemHealth(const SystemHealthSnapshot& snapshot) = 0;
    
    /**
     * @brief Get active faults
     * @return Vector of active maintenance messages
     */
    virtual std::vector<MaintenanceMessage> getActiveFaults() const = 0;
    
    /**
     * @brief Get fault history
     * @param start_time Start of time range (optional)
     * @param end_time End of time range (optional)
     * @return Vector of historical fault messages
     */
    virtual std::vector<MaintenanceMessage> getFaultHistory(
        const TimePoint& start_time = TimePoint(),
        const TimePoint& end_time = TimePoint()) const = 0;
    
    /**
     * @brief Register a diagnostic test
     * @param test Diagnostic test definition
     * @return Status code indicating success or failure
     */
    virtual StatusCode registerDiagnosticTest(const DiagnosticTest& test) = 0;
    
    /**
     * @brief Run a diagnostic test
     * @param test_id Test identifier
     * @param results Output parameter for test results
     * @return Status code indicating success or failure
     */
    virtual StatusCode runDiagnosticTest(const std::string& test_id,
                                       std::map<std::string, std::string>& results) = 0;
    
    /**
     * @brief Run all diagnostic tests
     * @param ground_mode_only Only run tests safe for ground mode
     * @return Map of test ID to results
     */
    virtual std::map<std::string, std::map<std::string, std::string>> 
        runAllDiagnostics(bool ground_mode_only = true) = 0;
    
    /**
     * @brief Get system configuration data
     * @return Configuration data map
     */
    virtual std::map<std::string, std::string> getConfigurationData() const = 0;
    
    /**
     * @brief Get performance trend data
     * @param parameter Parameter name
     * @param duration Time duration to retrieve
     * @return Time series data
     */
    virtual std::vector<std::pair<TimePoint, double>> getPerformanceTrend(
        const std::string& parameter,
        std::chrono::hours duration) const = 0;
    
    /**
     * @brief Generate maintenance report
     * @param filepath Path to save report
     * @param include_history Include fault history
     * @return Status code indicating success or failure
     */
    virtual StatusCode generateMaintenanceReport(const std::string& filepath,
                                               bool include_history = true) const = 0;
    
    /**
     * @brief Register callback for maintenance alerts
     * @param callback Function to call on new maintenance message
     * @param min_priority Minimum priority to trigger callback
     * @return Callback ID for later removal
     */
    virtual int registerMaintenanceCallback(
        std::function<void(const MaintenanceMessage&)> callback,
        MaintenancePriority min_priority = MaintenancePriority::ADVISORY) = 0;
    
    /**
     * @brief Unregister maintenance callback
     * @param callback_id ID returned from registerMaintenanceCallback
     * @return true if callback was removed
     */
    virtual bool unregisterMaintenanceCallback(int callback_id) = 0;
    
    /**
     * @brief Perform built-in test
     * @return Status code indicating success or failure
     */
    virtual StatusCode performBuiltInTest() = 0;
    
    /**
     * @brief Check if interface is healthy
     * @return true if operating normally
     */
    virtual bool isHealthy() const = 0;
    
    /**
     * @brief Get interface performance metrics
     */
    struct PerformanceMetrics {
        uint64_t messages_sent = 0;
        uint64_t messages_received = 0;
        uint64_t faults_reported = 0;
        uint64_t faults_cleared = 0;
        uint64_t diagnostics_run = 0;
        uint64_t transmission_errors = 0;
        double average_latency_ms = 0.0;
        bool communication_healthy = true;
    };
    virtual PerformanceMetrics getPerformanceMetrics() const = 0;
};

/**
 * @brief Standard implementation of maintenance computer interface
 * 
 * Implements ARINC 624 compliant Central Maintenance Computer interface
 * with comprehensive diagnostic and fault reporting capabilities.
 * 
 * DAL: C (major failure condition)
 */
class StandardMaintenanceComputerInterface : public MaintenanceComputerInterface {
public:
    StandardMaintenanceComputerInterface();
    ~StandardMaintenanceComputerInterface() override;
    
    StatusCode initialize(const MaintenanceComputerConfig& config) override;
    StatusCode shutdown() override;
    
    StatusCode reportFault(const MaintenanceMessage& fault) override;
    StatusCode clearFault(const std::string& fault_code) override;
    StatusCode updateSystemHealth(const SystemHealthSnapshot& snapshot) override;
    
    std::vector<MaintenanceMessage> getActiveFaults() const override;
    std::vector<MaintenanceMessage> getFaultHistory(
        const TimePoint& start_time = TimePoint(),
        const TimePoint& end_time = TimePoint()) const override;
    
    StatusCode registerDiagnosticTest(const DiagnosticTest& test) override;
    StatusCode runDiagnosticTest(const std::string& test_id,
                               std::map<std::string, std::string>& results) override;
    std::map<std::string, std::map<std::string, std::string>> 
        runAllDiagnostics(bool ground_mode_only = true) override;
    
    std::map<std::string, std::string> getConfigurationData() const override;
    std::vector<std::pair<TimePoint, double>> getPerformanceTrend(
        const std::string& parameter,
        std::chrono::hours duration) const override;
    
    StatusCode generateMaintenanceReport(const std::string& filepath,
                                       bool include_history = true) const override;
    
    int registerMaintenanceCallback(
        std::function<void(const MaintenanceMessage&)> callback,
        MaintenancePriority min_priority = MaintenancePriority::ADVISORY) override;
    bool unregisterMaintenanceCallback(int callback_id) override;
    
    StatusCode performBuiltInTest() override;
    bool isHealthy() const override;
    PerformanceMetrics getPerformanceMetrics() const override;

private:
    /**
     * @brief Transmit message to maintenance computer
     * @param message Message to transmit
     * @return Status code indicating success or failure
     */
    StatusCode transmitMessage(const MaintenanceMessage& message);
    
    /**
     * @brief Process incoming maintenance computer commands
     */
    void processIncomingCommands();
    
    /**
     * @brief Update fault statistics
     * @param fault Fault to update statistics for
     */
    void updateFaultStatistics(MaintenanceMessage& fault);
    
    /**
     * @brief Perform predictive maintenance analysis
     */
    void performPredictiveAnalysis();
    
    /**
     * @brief Clean up old fault history
     */
    void cleanupFaultHistory();
    
    /**
     * @brief Monitor communication health
     */
    void monitorCommunicationHealth();
    
    /**
     * @brief Encode maintenance message for transmission
     * @param message Message to encode
     * @param encoded Output encoded data
     * @return Status code indicating success or failure
     */
    StatusCode encodeMaintenanceMessage(const MaintenanceMessage& message,
                                      std::vector<uint32_t>& encoded) const;
    
    /**
     * @brief Register standard autopilot diagnostic tests
     */
    void registerStandardDiagnostics();
    
    MaintenanceComputerConfig config_;
    
    // Bus interfaces
    std::unique_ptr<avionics::ARINC429Interface> arinc429_;
    std::unique_ptr<avionics::ARINC629Interface> arinc629_;
    
    // Fault management
    mutable std::mutex faults_mutex_;
    std::map<std::string, MaintenanceMessage> active_faults_;
    std::vector<MaintenanceMessage> fault_history_;
    
    // System health tracking
    mutable std::mutex health_mutex_;
    std::map<std::string, SystemHealthSnapshot> system_health_;
    std::map<std::string, std::vector<std::pair<TimePoint, double>>> performance_trends_;
    
    // Diagnostic tests
    mutable std::mutex diagnostic_mutex_;
    std::map<std::string, DiagnosticTest> diagnostic_tests_;
    std::map<std::string, std::map<std::string, std::string>> diagnostic_results_;
    
    // Configuration data
    mutable std::mutex config_mutex_;
    std::map<std::string, std::string> configuration_data_;
    
    // Callbacks
    mutable std::mutex callback_mutex_;
    std::map<int, std::pair<std::function<void(const MaintenanceMessage&)>, 
                           MaintenancePriority>> callbacks_;
    int next_callback_id_ = 1;
    
    // Performance metrics
    mutable std::mutex metrics_mutex_;
    PerformanceMetrics metrics_;
    
    // Outgoing messages use the bounded transport queue.
    std::mutex transmission_mutex_;
    std::mutex lifecycle_mutex_;
    std::queue<std::pair<TimePoint, std::vector<uint32_t>>> incoming_queue_;
    
    // State
    std::atomic<bool> initialized_{false};
    std::atomic<bool> healthy_{true};
    std::atomic<bool> communication_active_{false};
    
    // Timing
    std::chrono::steady_clock::time_point last_status_update_;
    std::chrono::steady_clock::time_point last_fault_scan_;
    std::chrono::steady_clock::time_point last_cleanup_;
};

/**
 * @brief Factory function to create maintenance computer interface
 * @return Unique pointer to interface instance
 */
std::unique_ptr<MaintenanceComputerInterface> createMaintenanceComputerInterface();

/**
 * @brief Standard autopilot fault codes
 */
namespace AutopilotFaultCodes {
    constexpr const char* FCC_CHANNEL_FAILURE = "AP-001";
    constexpr const char* SENSOR_MISMATCH = "AP-002";
    constexpr const char* CONTROL_LAW_FAULT = "AP-003";
    constexpr const char* ENVELOPE_VIOLATION = "AP-004";
    constexpr const char* MODE_TRANSITION_FAULT = "AP-005";
    constexpr const char* TIMING_OVERRUN = "AP-006";
    constexpr const char* MEMORY_FAULT = "AP-007";
    constexpr const char* BUS_COMMUNICATION_FAULT = "AP-008";
    constexpr const char* CONFIGURATION_MISMATCH = "AP-009";
    constexpr const char* SELF_TEST_FAILURE = "AP-010";
}

} // namespace ap

#endif // MAINTENANCE_COMPUTER_INTERFACE_H