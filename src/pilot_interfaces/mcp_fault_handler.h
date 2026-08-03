#ifndef MCP_FAULT_HANDLER_H
#define MCP_FAULT_HANDLER_H

#include "../../include/ap_types.h"
#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace pilot_interfaces {

/**
 * @brief MCP hardware fault types for fault isolation and handling
 */
enum class MCPFaultType : uint8_t {
    NONE = 0,
    // Button hardware faults
    STUCK_BUTTON_PRESSED,           // Button stuck in pressed state
    STUCK_BUTTON_RELEASED,          // Button not responding to press
    BUTTON_DEBOUNCE_FAILURE,        // Excessive contact bounce detected
    BUTTON_CROSS_TALK,              // Signal interference between buttons

    // Communication faults
    COMMUNICATION_TIMEOUT,          // No response from MCP hardware
    COMMUNICATION_CRC_ERROR,        // Data corruption detected
    COMMUNICATION_FRAMING_ERROR,    // Protocol framing error
    COMMUNICATION_OVERRUN,          // Buffer overrun detected
    COMMUNICATION_NOISE,            // Excessive communication noise

    // Power faults
    POWER_UNDERVOLTAGE,             // MCP supply voltage too low
    POWER_OVERVOLTAGE,              // MCP supply voltage too high
    POWER_OVERCURRENT,              // Excessive current draw
    POWER_BROWNOUT,                 // Temporary voltage drop detected
    POWER_ISOLATION_FAULT,          // Ground isolation failure

    // BIT faults
    BIT_RAM_FAILURE,                // MCP RAM test failed
    BIT_ROM_FAILURE,                // MCP ROM checksum failed
    BIT_WATCHDOG_FAILURE,           // Watchdog timer malfunction
    BIT_SELF_TEST_FAILURE,          // General self test failure
    BIT_LOOPBACK_FAILURE            // Loopback test failed
};

/**
 * @brief Fault severity levels for prioritization
 */
enum class MCPFaultSeverity : uint8_t {
    NONE = 0,                       // No fault
    INFORMATIONAL = 1,              // Logged only, no action required
    MINOR = 2,                      // Degraded operation possible
    MAJOR = 3,                      // Significant degradation
    CRITICAL = 4                    // MCP unusable, immediate action required
};

/**
 * @brief MCP BIT test categories
 */
enum class MCPBITCategory : uint8_t {
    POWER_ON_SELF_TEST,             // POST at power up
    CONTINUOUS_BIT,                 // Runtime monitoring
    INITIATED_BIT,                  // On demand testing
    PREFLIGHT_BIT                   // Pre flight check
};

/**
 * @brief Individual button hardware state tracking
 */
struct MCPButtonHardwareState {
    uint8_t button_id = 0;          // Button identifier
    bool current_state = false;     // Current pressed state
    bool last_valid_state = false;  // Last known good state
    bool state_observed = false;

    // Timing for stuck detection
    std::chrono::steady_clock::time_point state_change_time;
    std::chrono::steady_clock::time_point last_activity_time;
    uint32_t press_duration_ms = 0;
    uint32_t release_duration_ms = 0;

    // Contact quality metrics
    uint32_t bounce_count = 0;      // Detected bounces
    uint32_t valid_press_count = 0; // Valid presses
    uint32_t failed_press_count = 0;// Failed or invalid presses
    double contact_quality = 1.0;   // 0.0 to 1.0 quality score

    // Fault state
    bool is_stuck = false;
    bool has_hardware_fault = false;
    MCPFaultType active_fault = MCPFaultType::NONE;

    MCPButtonHardwareState() : state_change_time(std::chrono::steady_clock::now()),
                               last_activity_time(std::chrono::steady_clock::now()) {}
};

/**
 * @brief MCP communication link status
 */
struct MCPCommunicationStatus {
    bool link_active = false;                   // Communication link established
    bool data_valid = false;                    // Last received data was valid

    // Message statistics
    uint64_t messages_sent = 0;
    uint64_t messages_received = 0;
    uint64_t messages_lost = 0;
    uint64_t crc_errors = 0;
    uint64_t framing_errors = 0;
    uint64_t overrun_errors = 0;

    // Timing metrics
    std::chrono::steady_clock::time_point last_message_time;
    uint32_t last_latency_us = 0;               // Last message latency
    uint32_t average_latency_us = 0;            // Average latency
    uint32_t max_latency_us = 0;                // Maximum observed latency

    // Link quality
    double packet_loss_rate = 0.0;              // 0.0 to 1.0
    double signal_quality = 1.0;                // 0.0 to 1.0
    double error_rate = 0.0;                    // Errors per second

    // Watchdog
    bool watchdog_healthy = true;
    uint32_t watchdog_timeout_count = 0;

    // Fault state
    bool has_fault = false;
    MCPFaultType active_fault = MCPFaultType::NONE;
    std::chrono::steady_clock::time_point fault_onset_time;

    MCPCommunicationStatus() : last_message_time(std::chrono::steady_clock::now()) {}
};

/**
 * @brief MCP power monitoring status
 */
struct MCPPowerStatus {
    // Voltage measurements
    double supply_voltage_v = 0.0;              // Main supply voltage
    double reference_voltage_v = 0.0;           // Reference voltage
    double backlight_voltage_v = 0.0;           // Display backlight voltage

    // Current measurements
    double total_current_ma = 0.0;              // Total current draw
    double button_matrix_current_ma = 0.0;      // Button scanning current
    double display_current_ma = 0.0;            // Display current
    double processor_current_ma = 0.0;          // MCP processor current

    // Power quality
    double voltage_ripple_mv = 0.0;             // Voltage ripple
    double noise_level_mv = 0.0;                // Noise amplitude
    bool power_stable = true;                   // Power stability flag

    // Operating limits
    double min_operating_voltage = 4.5;         // Minimum operating voltage
    double max_operating_voltage = 5.5;         // Maximum operating voltage
    double max_current_ma = 500.0;              // Maximum current limit

    // Fault state
    bool has_fault = false;
    MCPFaultType active_fault = MCPFaultType::NONE;
    std::chrono::steady_clock::time_point fault_onset_time;

    // Power history for trend analysis
    std::deque<std::pair<std::chrono::steady_clock::time_point, double>> voltage_history;
    std::deque<std::pair<std::chrono::steady_clock::time_point, double>> current_history;

    MCPPowerStatus() : fault_onset_time(std::chrono::steady_clock::now()) {}
};

/**
 * @brief MCP BIT (Built In Test) result structure
 */
struct MCPBITResult {
    MCPBITCategory category = MCPBITCategory::POWER_ON_SELF_TEST;
    std::string test_name;
    bool passed = false;
    double confidence = 0.0;                    // 0.0 to 1.0 confidence level
    MCPFaultType detected_fault = MCPFaultType::NONE;
    std::string failure_description;
    std::string corrective_action;
    std::chrono::steady_clock::time_point test_time;
    uint32_t execution_time_us = 0;
    std::map<std::string, double> test_metrics;

    MCPBITResult() : test_time(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Overall MCP hardware fault status
 */
struct MCPHardwareFaultStatus {
    bool has_active_fault = false;
    MCPFaultSeverity highest_severity = MCPFaultSeverity::NONE;
    std::vector<MCPFaultType> active_faults;

    // Component status
    MCPCommunicationStatus communication;
    MCPPowerStatus power;
    std::map<uint8_t, MCPButtonHardwareState> button_states;

    // BIT status
    bool post_passed = false;
    bool cbit_active = false;
    std::vector<MCPBITResult> recent_bit_results;

    // Overall health
    double health_score = 1.0;                  // 0.0 to 1.0
    bool mcp_operational = true;
    bool mcp_degraded = false;
    std::string operational_status;

    // Fault history
    std::deque<std::pair<std::chrono::steady_clock::time_point, MCPFaultType>> fault_history;
    uint32_t total_fault_count = 0;

    // Timing
    std::chrono::steady_clock::time_point last_update_time;
    std::chrono::steady_clock::time_point last_fault_time;
};

/**
 * @brief MCP fault handler configuration
 */
struct MCPFaultHandlerConfig {
    // Stuck button detection
    uint32_t stuck_button_threshold_ms = 30000; // 30 seconds for stuck detection
    uint32_t button_debounce_window_ms = 50;    // Debounce window
    uint32_t max_bounces_per_press = 5;         // Max allowed bounces

    // Communication monitoring
    uint32_t communication_timeout_ms = 100;    // Communication timeout
    uint32_t max_consecutive_errors = 3;        // Errors before fault
    uint32_t watchdog_period_ms = 50;           // Watchdog check period
    double max_packet_loss_rate = 0.01;         // 1% max packet loss

    // Power monitoring
    double min_voltage_v = 4.5;                 // Minimum voltage threshold
    double max_voltage_v = 5.5;                 // Maximum voltage threshold
    double max_current_ma = 500.0;              // Maximum current
    double max_ripple_mv = 50.0;                // Maximum voltage ripple
    uint32_t brownout_detection_ms = 10;        // Brownout detection window

    // BIT configuration
    uint32_t cbit_interval_ms = 1000;           // Continuous BIT interval
    uint32_t post_timeout_ms = 5000;            // POST timeout
    bool enable_auto_recovery = true;           // Automatic fault recovery

    // Fault handling
    uint32_t fault_history_max_size = 100;      // Maximum fault history size
    uint32_t fault_recovery_delay_ms = 1000;    // Delay before retry after fault
};

/**
 * @brief Mode Control Panel Hardware Fault Handler
 *
 * Implements comprehensive MCP hardware fault detection and handling including:
 *   Stuck button detection
 *   MCP communication failure handling
 *   MCP power monitoring
 *   MCP BIT (Built In Test)
 *
 * Compliant with DO 178C DAL B requirements for pilot interface monitoring.
 *
 * Requirements:
 * @requirement IR-AFDM-01 Receive pilot mode selection inputs via MCP interface
 * @requirement DR-FCC-06 Implement BIT capabilities for power up and continuous monitoring
 *
 * DAL: B (hazardous failure condition)
 */
class MCPFaultHandler {
public:
    /**
     * @brief Callback type for fault notifications
     */
    using FaultCallback = std::function<void(MCPFaultType, MCPFaultSeverity, const std::string&)>;

    /**
     * @brief Constructor with default configuration
     */
    MCPFaultHandler();

    /**
     * @brief Constructor with custom configuration
     * @param config Fault handler configuration
     */
    explicit MCPFaultHandler(const MCPFaultHandlerConfig& config);

    /**
     * @brief Destructor
     */
    ~MCPFaultHandler();

    // =====================================================================
    // Initialization and Configuration
    // =====================================================================

    /**
     * @brief Initialize the fault handler
     * @return Status code indicating success or failure
     */
    ap::StatusCode initialize();

    /**
     * @brief Configure fault handler parameters
     * @param config Configuration parameters
     * @return Status code indicating success or failure
     */
    ap::StatusCode configure(const MCPFaultHandlerConfig& config);

    /**
     * @brief Register callback for fault notifications
     * @param callback Callback function to invoke on fault detection
     */
    void registerFaultCallback(FaultCallback callback);

    // =====================================================================
    // Power On Self Test (POST)
    // =====================================================================

    /**
     * @brief Execute MCP power on self test
     * @return Status code indicating POST result
     *
     * @requirement DR-FCC-06 Implement BIT capabilities for power up
     */
    ap::StatusCode executePowerOnSelfTest();

    /**
     * @brief Get POST results
     * @return Vector of POST test results
     */
    std::vector<MCPBITResult> getPOSTResults() const;

    /**
     * @brief Check if POST has passed
     * @return True if POST passed
     */
    bool hasPOSTPassed() const;

    // =====================================================================
    // Continuous Built In Test (CBIT)
    // =====================================================================

    /**
     * @brief Start continuous built in testing
     * @return Status code indicating success or failure
     *
     * @requirement DR-FCC-06 Implement BIT capabilities for continuous monitoring
     */
    ap::StatusCode startContinuousBIT();

    /**
     * @brief Stop continuous built in testing
     */
    void stopContinuousBIT();

    /**
     * @brief Check if CBIT is running
     * @return True if CBIT is active
     */
    bool isCBITActive() const;

    /**
     * @brief Execute single CBIT cycle
     * @return Status code indicating result
     */
    ap::StatusCode executeCBITCycle();

    // =====================================================================
    // Initiated Built In Test (IBIT)
    // =====================================================================

    /**
     * @brief Execute initiated built in test
     * @return Vector of test results
     */
    std::vector<MCPBITResult> executeInitiatedBIT();

    // =====================================================================
    // Button Hardware Monitoring
    // =====================================================================

    /**
     * @brief Update button hardware state
     * @param button_id Button identifier
     * @param pressed Current pressed state
     * @param timestamp Timestamp of state change
     */
    void updateButtonState(uint8_t button_id, bool pressed,
                          std::chrono::steady_clock::time_point timestamp);

    /**
     * @brief Check for stuck buttons
     * @return Vector of button IDs that are stuck
     */
    std::vector<uint8_t> checkForStuckButtons();

    /**
     * @brief Get button hardware state
     * @param button_id Button identifier
     * @return Button hardware state
     */
    MCPButtonHardwareState getButtonHardwareState(uint8_t button_id) const;

    /**
     * @brief Check if button is operational
     * @param button_id Button identifier
     * @return True if button is working correctly
     */
    bool isButtonOperational(uint8_t button_id) const;

    // =====================================================================
    // Communication Monitoring
    // =====================================================================

    /**
     * @brief Process received MCP message
     * @param message_data Raw message data
     * @param length Message length
     * @param received_crc Received CRC value
     * @return True if message is valid
     */
    bool processReceivedMessage(const uint8_t* message_data, size_t length, uint32_t received_crc);

    /**
     * @brief Record sent message for tracking
     * @param message_id Message identifier
     */
    void recordSentMessage(uint32_t message_id);

    /**
     * @brief Update communication watchdog
     * @return True if watchdog is healthy
     */
    bool updateCommunicationWatchdog();

    /**
     * @brief Get communication status
     * @return Current communication status
     */
    MCPCommunicationStatus getCommunicationStatus() const;

    /**
     * @brief Check if communication link is healthy
     * @return True if communication is operational
     */
    bool isCommunicationHealthy() const;

    // =====================================================================
    // Power Monitoring
    // =====================================================================

    /**
     * @brief Update power measurements
     * @param supply_voltage_v Supply voltage in volts
     * @param total_current_ma Total current in milliamps
     */
    void updatePowerMeasurements(double supply_voltage_v, double total_current_ma);

    /**
     * @brief Update detailed power measurements
     * @param supply_v Supply voltage
     * @param ref_v Reference voltage
     * @param backlight_v Backlight voltage
     * @param total_ma Total current
     * @param button_ma Button matrix current
     * @param display_ma Display current
     * @param processor_ma Processor current
     */
    void updateDetailedPowerMeasurements(double supply_v, double ref_v, double backlight_v,
                                         double total_ma, double button_ma,
                                         double display_ma, double processor_ma);

    /**
     * @brief Get power status
     * @return Current power status
     */
    MCPPowerStatus getPowerStatus() const;

    /**
     * @brief Check if power is healthy
     * @return True if power is within operating limits
     */
    bool isPowerHealthy() const;

    // =====================================================================
    // Overall Fault Status
    // =====================================================================

    /**
     * @brief Update fault handler (call periodically)
     * @param dt Time since last update in seconds
     * @return Status code indicating update result
     */
    ap::StatusCode update(double dt);

    /**
     * @brief Get overall hardware fault status
     * @return Current fault status
     */
    MCPHardwareFaultStatus getFaultStatus() const;

    /**
     * @brief Check if any active fault exists
     * @return True if any fault is active
     */
    bool hasActiveFault() const;

    /**
     * @brief Get highest active fault severity
     * @return Highest severity level
     */
    MCPFaultSeverity getHighestFaultSeverity() const;

    /**
     * @brief Check if MCP is operational
     * @return True if MCP can accept inputs
     */
    bool isMCPOperational() const;

    /**
     * @brief Check if MCP is in degraded mode
     * @return True if MCP is operational but degraded
     */
    bool isMCPDegraded() const;

    // =====================================================================
    // Fault Recovery
    // =====================================================================

    /**
     * @brief Attempt to recover from fault
     * @param fault_type Fault type to recover from
     * @return True if recovery successful
     */
    bool attemptFaultRecovery(MCPFaultType fault_type);

    /**
     * @brief Clear specific fault
     * @param fault_type Fault to clear
     */
    void clearFault(MCPFaultType fault_type);

    /**
     * @brief Clear all faults
     */
    void clearAllFaults();

    /**
     * @brief Reset fault history
     */
    void resetFaultHistory();

    // =====================================================================
    // Diagnostics and Reporting
    // =====================================================================

    /**
     * @brief Get fault statistics
     * @return Map of fault statistics
     */
    std::map<std::string, double> getFaultStatistics() const;

    /**
     * @brief Get health metrics
     * @return Map of health metrics for certification
     */
    std::map<std::string, double> getHealthMetrics() const;

    /**
     * @brief Generate fault report for certification
     * @return Formatted fault report string
     */
    std::string generateFaultReport() const;

    /**
     * @brief Generate BIT report for certification
     * @return Formatted BIT report string
     *
     * @requirement DR-FCC-06 BIT certification evidence
     */
    std::string generateBITReport() const;

    /**
     * @brief Get fault type name string
     * @param fault_type Fault type
     * @return Human readable fault name
     */
    static std::string getFaultTypeName(MCPFaultType fault_type);

    /**
     * @brief Get fault severity name string
     * @param severity Severity level
     * @return Human readable severity name
     */
    static std::string getFaultSeverityName(MCPFaultSeverity severity);

private:
    // =====================================================================
    // Internal Fault Detection Methods
    // =====================================================================

    /**
     * @brief Detect stuck button condition
     * @param button_state Button state to check
     * @return Detected fault type
     */
    MCPFaultType detectStuckButton(MCPButtonHardwareState& button_state);

    /**
     * @brief Detect communication faults
     * @return Detected fault type
     */
    MCPFaultType detectCommunicationFault();

    /**
     * @brief Detect power faults
     * @return Detected fault type
     */
    MCPFaultType detectPowerFault();

    /**
     * @brief Calculate button contact quality
     * @param button_state Button state to analyze
     * @return Quality score 0.0 to 1.0
     */
    double calculateButtonContactQuality(const MCPButtonHardwareState& button_state) const;

    /**
     * @brief Calculate communication link quality
     * @return Quality score 0.0 to 1.0
     */
    double calculateCommunicationQuality() const;

    /**
     * @brief Calculate power health score
     * @return Health score 0.0 to 1.0
     */
    double calculatePowerHealthScore() const;

    /**
     * @brief Calculate overall MCP health score
     * @return Health score 0.0 to 1.0
     */
    double calculateOverallHealthScore() const;

    // =====================================================================
    // BIT Test Implementations
    // =====================================================================

    /**
     * @brief Execute button loopback test
     * @return Test result
     */
    MCPBITResult executeButtonLoopbackTest();

    /**
     * @brief Execute communication integrity test
     * @return Test result
     */
    MCPBITResult executeCommunicationTest();

    /**
     * @brief Execute power supply test
     * @return Test result
     */
    MCPBITResult executePowerSupplyTest();

    /**
     * @brief Execute watchdog test
     * @return Test result
     */
    MCPBITResult executeWatchdogTest();

    /**
     * @brief Execute memory test
     * @return Test result
     */
    MCPBITResult executeMemoryTest();

    // =====================================================================
    // Utility Methods
    // =====================================================================

    /**
     * @brief Calculate CRC32 for data
     * @param data Data buffer
     * @param length Data length
     * @return CRC32 value
     */
    uint32_t calculateCRC32(const uint8_t* data, size_t length) const;

    /**
     * @brief Get severity for fault type
     * @param fault_type Fault type
     * @return Corresponding severity
     */
    MCPFaultSeverity getSeverityForFault(MCPFaultType fault_type) const;

    /**
     * @brief Record fault occurrence
     * @param fault_type Fault type
     * @param description Fault description
     */
    void recordFault(MCPFaultType fault_type, const std::string& description);

    /**
     * @brief Invoke fault callbacks
     * @param fault_type Fault type
     * @param severity Fault severity
     * @param description Fault description
     */
    void invokeFaultCallbacks(MCPFaultType fault_type, MCPFaultSeverity severity,
                             const std::string& description);

    /**
     * @brief Update fault status
     */
    void updateFaultStatus();

    // =====================================================================
    // Member Variables
    // =====================================================================

    // Configuration
    MCPFaultHandlerConfig config_;

    // Fault status
    MCPHardwareFaultStatus fault_status_;

    // BIT state
    bool initialized_ = false;
    bool post_passed_ = false;
    bool cbit_active_ = false;
    std::vector<MCPBITResult> post_results_;
    std::vector<MCPBITResult> cbit_results_;
    std::chrono::steady_clock::time_point last_cbit_time_;

    // Communication tracking
    uint32_t expected_message_id_ = 0;
    std::chrono::steady_clock::time_point last_watchdog_update_;

    // Callbacks
    std::vector<FaultCallback> fault_callbacks_;

    // Thread safety
    mutable std::mutex mutex_;

    // Statistics
    uint64_t total_updates_ = 0;
    uint64_t total_faults_detected_ = 0;
    uint64_t total_faults_recovered_ = 0;
    std::chrono::steady_clock::time_point start_time_;

    // CRC table for fast CRC32 calculation
    static constexpr size_t CRC_TABLE_SIZE = 256;
    std::array<uint32_t, CRC_TABLE_SIZE> crc_table_;

    /**
     * @brief Initialize CRC lookup table
     */
    void initializeCRCTable();
};

} // namespace pilot_interfaces

#endif // MCP_FAULT_HANDLER_H
