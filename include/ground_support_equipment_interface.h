#ifndef GROUND_SUPPORT_EQUIPMENT_INTERFACE_H
#define GROUND_SUPPORT_EQUIPMENT_INTERFACE_H

#include "ap_types.h"
#include "error_management.h"
#include "arinc_429_interface.h"
#include <chrono>
#include <condition_variable>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <mutex>
#include <functional>

namespace ap {

/**
 * @brief GSE connection types
 */
enum class GSEConnectionType {
    ETHERNET,          // Standard Ethernet connection
    ARINC_429,         // ARINC 429 test bus
    ARINC_629,         // ARINC 629 test bus
    RS422,             // Serial connection
    USB,               // USB connection for portable GSE
    WIRELESS           // Wireless connection (restricted use)
};

/**
 * @brief GSE operation modes
 */
enum class GSEOperationMode {
    MONITOR_ONLY,      // Read-only monitoring
    INTERACTIVE,       // Interactive testing
    AUTOMATED_TEST,    // Automated test sequences
    CALIBRATION,       // System calibration mode
    SOFTWARE_LOAD,     // Software loading mode
    DATA_DOWNLOAD      // Data download mode
};

/**
 * @brief GSE access levels
 */
enum class GSEAccessLevel {
    BASIC,             // Basic monitoring access
    TECHNICIAN,        // Technician level access
    ENGINEER,          // Engineering access
    MANUFACTURER       // Full manufacturer access
};

/**
 * @brief GSE command structure
 */
struct GSECommand {
    std::string command_id;
    std::string command_type;
    std::map<std::string, std::string> parameters;
    GSEAccessLevel required_access_level;
    TimePoint timestamp;
    std::string originator;
    bool requires_confirmation;
};

/**
 * @brief GSE test sequence definition
 */
struct GSETestSequence {
    std::string sequence_id;
    std::string sequence_name;
    std::string description;
    std::vector<GSECommand> commands;
    std::chrono::seconds estimated_duration;
    GSEAccessLevel required_access_level;
    std::vector<std::string> prerequisites;
    std::map<std::string, std::string> expected_results;
    bool safety_critical;
};

/**
 * @brief GSE data download request
 */
struct GSEDataRequest {
    std::string request_id;
    std::string data_type;      // e.g., "fault_history", "performance_data"
    TimePoint start_time;        // Optional time range start
    TimePoint end_time;          // Optional time range end
    std::vector<std::string> parameters; // Specific parameters to download
    std::string format;          // Output format (JSON, CSV, Binary)
    size_t max_size_bytes;       // Maximum download size
};

/**
 * @brief GSE calibration data
 */
struct GSECalibrationData {
    std::string parameter_name;
    double reference_value;
    double measured_value;
    double correction_factor;
    TimePoint calibration_time;
    std::string technician_id;
    bool calibration_passed;
    std::string certificate_number;
};

/**
 * @brief GSE session information
 */
struct GSESession {
    std::string session_id;
    TimePoint start_time;
    TimePoint end_time;
    GSEConnectionType connection_type;
    GSEOperationMode operation_mode;
    GSEAccessLevel access_level;
    std::string user_id;
    std::string gse_equipment_id;
    std::string aircraft_tail_number;
    std::vector<std::string> activities_performed;
    bool session_active;
};

/**
 * @brief GSE interface configuration
 */
struct GSEInterfaceConfig {
    // Connection settings
    GSEConnectionType default_connection_type = GSEConnectionType::ETHERNET;
    std::string connection_address;           // IP address or port
    uint16_t connection_port = 8080;         // Network port
    
    // Security settings
    bool enable_authentication = true;
    bool enable_encryption = true;
    std::chrono::seconds session_timeout{3600}; // 1 hour default
    size_t max_concurrent_sessions = 3;
    
    // Operation settings
    bool enable_safety_interlocks = true;     // Prevent unsafe operations
    bool enable_audit_logging = true;         // Log all GSE activities
    bool enable_remote_monitoring = false;    // Allow remote GSE connections
    
    // Performance settings
    std::chrono::milliseconds command_timeout{5000}; // 5 second timeout
    size_t max_command_queue_size = 100;
    size_t max_data_transfer_rate_kbps = 1000; // 1 Mbps limit
};

/**
 * @brief Ground Support Equipment interface
 * 
 * Provides interface for ground support equipment to perform
 * maintenance, testing, calibration, and data download operations
 * on the autopilot system.
 * 
 * DAL: D (minor failure condition)
 */
class GroundSupportEquipmentInterface {
public:
    virtual ~GroundSupportEquipmentInterface() = default;
    
    /**
     * @brief Initialize the GSE interface
     * @param config Configuration parameters
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize(const GSEInterfaceConfig& config) = 0;
    
    /**
     * @brief Shutdown the interface
     * @return Status code indicating success or failure
     */
    virtual StatusCode shutdown() = 0;
    
    /**
     * @brief Start a GSE session
     * @param user_id User identifier
     * @param access_level Requested access level
     * @param credentials Authentication credentials
     * @param session Output session information
     * @return Status code indicating success or failure
     */
    virtual StatusCode startSession(const std::string& user_id,
                                  GSEAccessLevel access_level,
                                  const std::map<std::string, std::string>& credentials,
                                  GSESession& session) = 0;
    
    /**
     * @brief End a GSE session
     * @param session_id Session to end
     * @return Status code indicating success or failure
     */
    virtual StatusCode endSession(const std::string& session_id) = 0;
    
    /**
     * @brief Execute a GSE command
     * @param session_id Active session ID
     * @param command Command to execute
     * @param response Output response data
     * @return Status code indicating success or failure
     */
    virtual StatusCode executeCommand(const std::string& session_id,
                                    const GSECommand& command,
                                    std::map<std::string, std::string>& response) = 0;
    
    /**
     * @brief Run a test sequence
     * @param session_id Active session ID
     * @param sequence Test sequence to run
     * @param results Output test results
     * @return Status code indicating success or failure
     */
    virtual StatusCode runTestSequence(const std::string& session_id,
                                     const GSETestSequence& sequence,
                                     std::map<std::string, std::string>& results) = 0;
    
    /**
     * @brief Download system data
     * @param session_id Active session ID
     * @param request Data download request
     * @param data Output data buffer
     * @return Status code indicating success or failure
     */
    virtual StatusCode downloadData(const std::string& session_id,
                                  const GSEDataRequest& request,
                                  std::vector<uint8_t>& data) = 0;
    
    /**
     * @brief Upload software to the system
     * @param session_id Active session ID
     * @param software_id Software package identifier
     * @param data Software data
     * @param verification_data Checksum/signature data
     * @return Status code indicating success or failure
     */
    virtual StatusCode uploadSoftware(const std::string& session_id,
                                    const std::string& software_id,
                                    const std::vector<uint8_t>& data,
                                    const std::vector<uint8_t>& verification_data) = 0;
    
    /**
     * @brief Perform system calibration
     * @param session_id Active session ID
     * @param calibration_data Calibration parameters and values
     * @return Status code indicating success or failure
     */
    virtual StatusCode performCalibration(const std::string& session_id,
                                        std::vector<GSECalibrationData>& calibration_data) = 0;
    
    /**
     * @brief Get system status snapshot
     * @param session_id Active session ID
     * @param status Output status data
     * @return Status code indicating success or failure
     */
    virtual StatusCode getSystemStatus(const std::string& session_id,
                                     std::map<std::string, std::string>& status) = 0;
    
    /**
     * @brief Enable/disable test mode
     * @param session_id Active session ID
     * @param enable True to enable test mode
     * @param test_config Test mode configuration
     * @return Status code indicating success or failure
     */
    virtual StatusCode setTestMode(const std::string& session_id,
                                 bool enable,
                                 const std::map<std::string, std::string>& test_config = {}) = 0;
    
    /**
     * @brief Get available test sequences
     * @param session_id Active session ID
     * @return Vector of available test sequences
     */
    virtual std::vector<GSETestSequence> getAvailableTests(const std::string& session_id) const = 0;
    
    /**
     * @brief Get active sessions
     * @return Vector of active GSE sessions
     */
    virtual std::vector<GSESession> getActiveSessions() const = 0;
    
    /**
     * @brief Register callback for GSE events
     * @param callback Function to call on GSE events
     * @return Callback ID for later removal
     */
    virtual int registerEventCallback(
        std::function<void(const std::string& event_type, 
                         const std::map<std::string, std::string>& event_data)> callback) = 0;
    
    /**
     * @brief Unregister event callback
     * @param callback_id ID returned from registerEventCallback
     * @return true if callback was removed
     */
    virtual bool unregisterEventCallback(int callback_id) = 0;
    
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
        uint64_t sessions_started = 0;
        uint64_t commands_executed = 0;
        uint64_t tests_run = 0;
        uint64_t data_bytes_downloaded = 0;
        uint64_t data_bytes_uploaded = 0;
        uint64_t calibrations_performed = 0;
        uint64_t authentication_failures = 0;
        uint64_t command_timeouts = 0;
        double average_command_latency_ms = 0.0;
        bool interface_healthy = true;
    };
    virtual PerformanceMetrics getPerformanceMetrics() const = 0;
    
    /**
     * @brief Generate GSE activity report
     * @param filepath Path to save report
     * @param start_time Start of report period
     * @param end_time End of report period
     * @return Status code indicating success or failure
     */
    virtual StatusCode generateActivityReport(const std::string& filepath,
                                            const TimePoint& start_time = TimePoint(),
                                            const TimePoint& end_time = TimePoint()) const = 0;
};

/**
 * @brief Standard implementation of GSE interface
 * 
 * Provides secure ground support equipment interface with
 * comprehensive testing and maintenance capabilities.
 * 
 * DAL: D (minor failure condition)
 */
class StandardGroundSupportEquipmentInterface : public GroundSupportEquipmentInterface {
public:
    StandardGroundSupportEquipmentInterface();
    ~StandardGroundSupportEquipmentInterface() override;
    
    StatusCode initialize(const GSEInterfaceConfig& config) override;
    StatusCode shutdown() override;
    
    StatusCode startSession(const std::string& user_id,
                          GSEAccessLevel access_level,
                          const std::map<std::string, std::string>& credentials,
                          GSESession& session) override;
    StatusCode endSession(const std::string& session_id) override;
    
    StatusCode executeCommand(const std::string& session_id,
                            const GSECommand& command,
                            std::map<std::string, std::string>& response) override;
    
    StatusCode runTestSequence(const std::string& session_id,
                             const GSETestSequence& sequence,
                             std::map<std::string, std::string>& results) override;
    
    StatusCode downloadData(const std::string& session_id,
                          const GSEDataRequest& request,
                          std::vector<uint8_t>& data) override;
    
    StatusCode uploadSoftware(const std::string& session_id,
                            const std::string& software_id,
                            const std::vector<uint8_t>& data,
                            const std::vector<uint8_t>& verification_data) override;
    
    StatusCode performCalibration(const std::string& session_id,
                                std::vector<GSECalibrationData>& calibration_data) override;
    
    StatusCode getSystemStatus(const std::string& session_id,
                             std::map<std::string, std::string>& status) override;
    
    StatusCode setTestMode(const std::string& session_id,
                         bool enable,
                         const std::map<std::string, std::string>& test_config = {}) override;
    
    std::vector<GSETestSequence> getAvailableTests(const std::string& session_id) const override;
    std::vector<GSESession> getActiveSessions() const override;
    
    int registerEventCallback(
        std::function<void(const std::string&, const std::map<std::string, std::string>&)> callback) override;
    bool unregisterEventCallback(int callback_id) override;
    
    StatusCode performBuiltInTest() override;
    bool isHealthy() const override;
    PerformanceMetrics getPerformanceMetrics() const override;
    StatusCode generateActivityReport(const std::string& filepath,
                                    const TimePoint& start_time = TimePoint(),
                                    const TimePoint& end_time = TimePoint()) const override;

private:
    /**
     * @brief Authenticate user credentials
     * @param user_id User identifier
     * @param access_level Requested access level
     * @param credentials User credentials
     * @return true if authentication successful
     */
    bool authenticateUser(const std::string& user_id,
                         GSEAccessLevel access_level,
                         const std::map<std::string, std::string>& credentials);
    
    /**
     * @brief Validate session and access level
     * @param session_id Session to validate
     * @param required_access Minimum required access level
     * @return true if session is valid with sufficient access
     */
    bool validateSession(const std::string& session_id,
                        GSEAccessLevel required_access = GSEAccessLevel::BASIC);
    
    /**
     * @brief Check safety interlocks
     * @param command Command to check
     * @return true if command is safe to execute
     */
    bool checkSafetyInterlocks(const GSECommand& command);
    
    /**
     * @brief Log GSE activity
     * @param session_id Session ID
     * @param activity Activity description
     * @param details Additional details
     */
    void logActivity(const std::string& session_id,
                    const std::string& activity,
                    const std::map<std::string, std::string>& details = {});
    
    /**
     * @brief Execute system command
     * @param command Command to execute
     * @param response Output response
     * @return Status code
     */
    StatusCode executeSystemCommand(const GSECommand& command,
                                  std::map<std::string, std::string>& response);
    
    /**
     * @brief Monitor session timeouts
     */
    void monitorSessionTimeouts();
    
    /**
     * @brief Initialize standard test sequences
     */
    void initializeStandardTests();
    
    /**
     * @brief Notify event callbacks
     * @param event_type Type of event
     * @param event_data Event data
     */
    void notifyEventCallbacks(const std::string& event_type,
                            const std::map<std::string, std::string>& event_data);
    
    GSEInterfaceConfig config_;
    
    // Communication interface
    std::unique_ptr<avionics::ARINC429Interface> arinc429_;
    
    // Session management
    mutable std::mutex sessions_mutex_;
    std::map<std::string, GSESession> active_sessions_;
    std::map<std::string, TimePoint> session_last_activity_;
    
    // Test sequences
    mutable std::mutex tests_mutex_;
    std::vector<GSETestSequence> available_tests_;
    
    // Activity logging
    mutable std::mutex activity_mutex_;
    struct ActivityLog {
        TimePoint timestamp;
        std::string session_id;
        std::string activity;
        std::map<std::string, std::string> details;
    };
    std::vector<ActivityLog> activity_history_;
    
    // Callbacks
    mutable std::mutex callback_mutex_;
    std::map<int, std::function<void(const std::string&, 
                                    const std::map<std::string, std::string>&)>> callbacks_;
    int next_callback_id_ = 1;
    
    // Performance metrics
    mutable std::mutex metrics_mutex_;
    PerformanceMetrics metrics_;
    
    // State
    std::atomic<bool> initialized_{false};
    std::atomic<bool> healthy_{true};
    std::atomic<bool> test_mode_active_{false};
    
    // Session monitoring thread
    std::thread monitor_thread_;
    std::atomic<bool> monitoring_active_{false};
    std::condition_variable monitoring_condition_;
    std::mutex monitoring_mutex_;
};

/**
 * @brief Factory function to create GSE interface
 * @return Unique pointer to interface instance
 */
std::unique_ptr<GroundSupportEquipmentInterface> createGroundSupportEquipmentInterface();

/**
 * @brief Standard GSE commands
 */
namespace GSECommands {
    constexpr const char* SYSTEM_RESET = "SYS_RESET";
    constexpr const char* RUN_SELF_TEST = "RUN_SELF_TEST";
    constexpr const char* CLEAR_FAULTS = "CLEAR_FAULTS";
    constexpr const char* DOWNLOAD_LOGS = "DOWNLOAD_LOGS";
    constexpr const char* SET_PARAMETER = "SET_PARAMETER";
    constexpr const char* GET_PARAMETER = "GET_PARAMETER";
    constexpr const char* ENABLE_DEBUG_MODE = "ENABLE_DEBUG";
    constexpr const char* DISABLE_DEBUG_MODE = "DISABLE_DEBUG";
    constexpr const char* FORCE_FAILOVER = "FORCE_FAILOVER";
    constexpr const char* VERIFY_CONFIGURATION = "VERIFY_CONFIG";
}

} // namespace ap

#endif // GROUND_SUPPORT_EQUIPMENT_INTERFACE_H
