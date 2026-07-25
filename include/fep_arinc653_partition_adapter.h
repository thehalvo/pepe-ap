#ifndef FEP_ARINC653_PARTITION_ADAPTER_H
#define FEP_ARINC653_PARTITION_ADAPTER_H

#include "ap_types.h"
#include "flight_envelope_protection.h"
#include "fep_recovery_trajectory_optimizer.h"
#include "stall_protection.h"
#include "watchdog_monitor.h"
#include "certification.h"
#include <memory>
#include <map>
#include <mutex>
#include <functional>
#include <chrono>
#include <atomic>
#include <vector>
#include <string>

namespace autopilot {
namespace arinc653 {
    class IntegratedPartitionManager;
    class APEX_Interface;
    using PartitionId = uint32_t;
    using SystemTime = std::chrono::microseconds;
    struct PartitionMetrics;
    enum class ErrorCode;
    enum class PartitionOperatingMode;
}
}

namespace ap {

/**
 * @brief ARINC 653 partition types for FEP functions
 *
 * Maps FEP logical functions to ARINC 653 partition identifiers
 * for IMA platform integration per DR-FEP-04
 *
 * These partitions are separate from FCC partitions to ensure
 * FEP can continue providing envelope protection even if FCC fails
 */
enum class FEPPartitionType : uint32_t {
    ENVELOPE_MONITORING = 100,       // Envelope limit monitoring (DAL A)
    PROTECTION_LOGIC = 101,          // Protection activation logic (DAL A)
    WARNING_GENERATION = 102,        // Visual/aural warning generation (DAL A)
    SENSOR_VALIDATION = 103,         // FEP sensor input validation (DAL A)
    RECOVERY_TRAJECTORY = 104        // Recovery trajectory computation (DAL A)
};

/**
 * @brief FEP partition isolation status
 *
 * Tracks isolation state between FEP and FCC partitions
 */
struct FEPPartitionIsolationStatus {
    bool fep_partition_active;
    bool fcc_partition_active;
    bool isolation_enforced;
    bool fcc_failure_detected;
    bool fep_operating_independently;
    std::chrono::steady_clock::time_point last_fcc_heartbeat;
    std::chrono::steady_clock::time_point fcc_failure_time;
    uint32_t fcc_failure_count;
    std::string isolation_status_message;
};

/**
 * @brief FEP watchdog configuration independent from FCC
 *
 * FEP has its own watchdog to ensure continued protection even
 * if FCC watchdog fails or FCC partition becomes unresponsive
 */
struct FEPWatchdogConfiguration {
    uint32_t timeout_ms;                  // Watchdog timeout (50ms per SR-FCC-08, but FEP specific)
    uint32_t max_missed_kicks;            // Maximum missed kicks before recovery action
    bool auto_recovery_enabled;           // Enable automatic recovery on timeout
    bool independent_from_fcc;            // True indicates FEP watchdog is independent
    std::function<void()> timeout_callback;  // Callback on watchdog timeout
};

/**
 * @brief FEP ARINC 653 port configuration for inter-partition communication
 */
struct FEPPortConfiguration {
    std::string port_name;
    bool is_source;
    uint32_t max_message_size;
    autopilot::arinc653::SystemTime refresh_period;
    autopilot::arinc653::SystemTime validity_duration;
    bool is_queuing_port;
    uint32_t max_nb_messages;  // Only for queuing ports
};

/**
 * @brief Protection status message for ARINC 653 inter-partition communication
 *
 * Used to send FEP protection status to other partitions
 */
struct FEPProtectionMessage {
    bool protection_active;
    LimitType active_limit;
    ProtectionAction action;
    double protection_authority;  // 0.0 to 1.0
    std::chrono::steady_clock::time_point timestamp;
    uint32_t sequence_number;
    uint32_t checksum;
};

/**
 * @brief FEP sensor data message for ARINC 653 inter-partition communication
 *
 * Used to receive validated sensor data in FEP partition
 */
struct FEPSensorDataMessage {
    double airspeed_kts;
    double altitude_ft;
    double aoa_deg;
    double pitch_deg;
    double roll_deg;
    double vertical_speed_fpm;
    double load_factor_g;
    bool data_valid;
    std::chrono::steady_clock::time_point timestamp;
    uint32_t sequence_number;
    uint32_t checksum;
};

/**
 * @brief FEP command output message for ARINC 653 inter-partition communication
 *
 * Used to send FEP protection commands to FCC partition
 */
struct FEPCommandMessage {
    double pitch_command_deg;
    double roll_command_deg;
    double yaw_command_deg;
    double throttle_command;
    bool override_active;
    ProtectionAction action;
    std::chrono::steady_clock::time_point timestamp;
    uint32_t sequence_number;
    uint32_t checksum;
};

/**
 * @brief ARINC 653 execution context for FEP partition-aware operations
 */
struct FEP_ARINC653ExecutionContext {
    FEPPartitionType partition_type;
    autopilot::arinc653::PartitionId arinc_partition_id;
    uint32_t process_id;
    autopilot::arinc653::SystemTime budget_remaining;
    autopilot::arinc653::PartitionOperatingMode operating_mode;
    bool is_active;
    bool fcc_isolated;  // True if FEP is operating with FCC isolated
    std::chrono::steady_clock::time_point activation_time;
};

/**
 * @brief ARINC 653 partition health status for FEP
 */
struct FEPPartitionHealthStatus {
    FEPPartitionType partition_type;
    bool is_healthy;
    uint32_t consecutive_deadline_misses;
    uint32_t consecutive_budget_overruns;
    uint32_t watchdog_kicks;
    uint32_t watchdog_timeouts;
    std::chrono::steady_clock::time_point last_execution;
    std::chrono::steady_clock::time_point last_watchdog_kick;
    std::string status_message;
};

/**
 * @brief Certification data for FEP ARINC 653 partition integration
 */
struct FEPPartitionCertificationData {
    bool arinc653_mode_enabled;
    bool fep_partition_independent;
    bool fcc_isolation_verified;
    uint32_t total_partition_switches;
    uint32_t total_budget_overruns;
    uint32_t total_deadline_misses;
    uint32_t fcc_failures_survived;
    uint32_t independent_operation_periods;
    uint32_t watchdog_kicks_total;
    uint32_t watchdog_timeouts_total;
    uint32_t inter_partition_messages_sent;
    uint32_t inter_partition_messages_received;
    uint32_t message_integrity_failures;
    std::vector<std::string> verification_logs;
    std::chrono::steady_clock::time_point initialization_time;
    std::chrono::steady_clock::time_point last_certification_check;
};

/**
 * @brief FCC failure notification for FEP isolation trigger
 */
struct FCCFailureNotification {
    uint32_t fcc_partition_id;
    uint32_t error_code;
    std::string error_description;
    std::chrono::steady_clock::time_point failure_time;
    bool requires_fep_isolation;
};

/**
 * @brief ARINC 653 Partition Adapter for Flight Envelope Protection
 *
 * Provides integration between the FEP module and ARINC 653 partition
 * APIs when hosted on Integrated Modular Avionics (IMA) platforms.
 *
 * This adapter implements DR-FEP-04 requirement:
 * "The system shall implement protection logic independent of primary
 *  autopilot control laws" with partition level isolation.
 *
 * Key Features:
 * - FEP specific ARINC 653 APEX interface integration
 * - Independent watchdog timer separate from FCC watchdog
 * - Explicit partition isolation from FCC
 * - Automatic FCC failure detection and isolation
 * - FEP continues operation when FCC partition fails
 * - Inter-partition communication via sampling and queuing ports
 * - Temporal and spatial partitioning enforcement
 * - Health monitoring and fault detection
 * - DO-178C DAL A compliance evidence generation
 *
 * DAL: A (catastrophic failure condition) - FEP failures can affect
 *      flight safety if envelope protection is lost
 *
 * Requirement: DR-FEP-04
 */
class FEP_ARINC653_PartitionAdapter {
public:
    /**
     * @brief Configuration for FEP ARINC 653 partition adapter
     */
    struct Configuration {
        bool enable_arinc653_mode;
        bool enable_temporal_partitioning;
        bool enable_spatial_partitioning;
        bool enable_health_monitoring;
        bool enable_fcc_isolation;             // Enable automatic FCC failure isolation
        bool enable_independent_watchdog;       // Enable FEP independent watchdog
        autopilot::arinc653::SystemTime major_frame_duration;
        autopilot::arinc653::SystemTime envelope_monitoring_budget;
        autopilot::arinc653::SystemTime protection_logic_budget;
        autopilot::arinc653::SystemTime warning_generation_budget;
        uint32_t max_consecutive_deadline_misses;
        uint32_t fcc_heartbeat_timeout_ms;      // Time before declaring FCC failure
        uint32_t fep_watchdog_timeout_ms;       // FEP independent watchdog timeout
        uint32_t message_validity_ms;
    };

    /**
     * @brief Construct FEP ARINC 653 partition adapter
     * @param fep Reference to FlightEnvelopeProtection instance
     */
    explicit FEP_ARINC653_PartitionAdapter(FlightEnvelopeProtection& fep);

    ~FEP_ARINC653_PartitionAdapter();

    /**
     * @brief Initialize FEP ARINC 653 partition integration
     * @param config Adapter configuration
     * @return Status code indicating success or failure
     */
    StatusCode initialize(const Configuration& config);

    /**
     * @brief Shutdown FEP ARINC 653 partition integration
     * @return Status code indicating success or failure
     */
    StatusCode shutdown();

    /**
     * @brief Check if ARINC 653 mode is enabled
     * @return True if ARINC 653 mode is active
     */
    bool isARINC653ModeEnabled() const;

    /**
     * @brief Check if FEP is operating independently from FCC
     * @return True if FEP is isolated and operating independently
     */
    bool isOperatingIndependently() const;

    // Partition Isolation APIs

    /**
     * @brief Enable FCC failure isolation mode
     *
     * When FCC partition fails, FEP will continue operating independently
     * using the last valid sensor data and maintaining envelope protection
     *
     * @return Status code indicating success or failure
     */
    StatusCode enableFCCIsolation();

    /**
     * @brief Disable FCC failure isolation mode
     *
     * Resumes normal FCC-FEP coordination when FCC recovers
     *
     * @return Status code indicating success or failure
     */
    StatusCode disableFCCIsolation();

    /**
     * @brief Check if FCC partition is healthy
     * @return True if FCC partition is responding normally
     */
    bool isFCCPartitionHealthy() const;

    /**
     * @brief Get FEP partition isolation status
     * @return Current isolation status
     */
    FEPPartitionIsolationStatus getIsolationStatus() const;

    /**
     * @brief Handle FCC failure notification
     *
     * Triggers FEP isolation mode and ensures continued protection
     *
     * @param notification FCC failure details
     * @return Status code indicating success or failure
     */
    StatusCode handleFCCFailure(const FCCFailureNotification& notification);

    /**
     * @brief Register FCC heartbeat to monitor health
     *
     * Called periodically by FCC partition coordinator to indicate
     * FCC is still operating. If heartbeats stop, FEP will isolate.
     */
    void registerFCCHeartbeat();

    // Independent Watchdog APIs

    /**
     * @brief Initialize FEP independent watchdog
     *
     * Creates a watchdog timer that is completely independent from
     * FCC watchdog, ensuring FEP can detect and recover from issues
     * even if FCC is non-responsive
     *
     * @param config Watchdog configuration
     * @return Status code indicating success or failure
     */
    StatusCode initializeIndependentWatchdog(const FEPWatchdogConfiguration& config);

    /**
     * @brief Kick the FEP independent watchdog
     *
     * Must be called periodically from FEP control loop
     *
     * @return Status code indicating success or failure
     */
    StatusCode kickWatchdog();

    /**
     * @brief Get FEP watchdog status
     * @return Current watchdog status
     */
    WatchdogStatus getWatchdogStatus() const;

    /**
     * @brief Check if FEP watchdog is independent from FCC
     * @return True if watchdog operates independently
     */
    bool isWatchdogIndependent() const;

    // Partition-Aware Execution APIs

    /**
     * @brief Execute envelope monitoring within ARINC 653 partition context
     *
     * Executes envelope limit monitoring within the ENVELOPE_MONITORING
     * partition using ARINC 653 APEX services. Ensures temporal isolation
     * and budget enforcement.
     *
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode executeEnvelopeMonitoringPartitioned(const AircraftState& state);

    /**
     * @brief Execute protection logic within ARINC 653 partition context
     *
     * @param commands Control commands to protect
     * @param protected_commands Output protected commands
     * @return Status code indicating success or failure
     */
    StatusCode executeProtectionLogicPartitioned(const ControlCommands& commands,
                                                  ControlCommands& protected_commands);

    /**
     * @brief Execute warning generation within ARINC 653 partition
     *
     * @param limits Current envelope limits
     * @return Status code indicating success or failure
     */
    StatusCode executeWarningGenerationPartitioned(const std::vector<EnvelopeLimit>& limits);

    /**
     * @brief Execute sensor validation within ARINC 653 partition
     *
     * Validates sensor data independently from FCC sensor processing
     *
     * @param sensor_data Input sensor data
     * @param validated_state Output validated aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode executeSensorValidationPartitioned(const FEPSensorDataMessage& sensor_data,
                                                   AircraftState& validated_state);

    /**
     * @brief Execute recovery trajectory computation within partition
     *
     * @param state Current aircraft state
     * @param limits Current envelope limits
     * @param trajectory Output recovery trajectory
     * @return Status code indicating success or failure
     */
    StatusCode executeRecoveryTrajectoryPartitioned(const AircraftState& state,
                                                     const std::vector<EnvelopeLimit>& limits,
                                                     RecoveryTrajectory& trajectory);

    // Inter-Partition Communication APIs

    /**
     * @brief Send protection status via ARINC 653 sampling port
     *
     * @param status Protection status message
     * @return Status code indicating success or failure
     */
    StatusCode writeProtectionStatus(const FEPProtectionMessage& status);

    /**
     * @brief Read sensor data from ARINC 653 sampling port
     *
     * @param data Output sensor data message
     * @param validity Output validity flag
     * @return Status code indicating success or failure
     */
    StatusCode readSensorData(FEPSensorDataMessage& data, bool& validity);

    /**
     * @brief Send FEP commands via ARINC 653 queuing port
     *
     * @param command FEP command message
     * @param timeout Maximum wait time
     * @return Status code indicating success or failure
     */
    StatusCode sendFEPCommand(const FEPCommandMessage& command,
                               autopilot::arinc653::SystemTime timeout);

    /**
     * @brief Receive FEP commands from ARINC 653 queuing port
     *
     * @param command Output FEP command message
     * @param timeout Maximum wait time
     * @return Status code indicating success or failure
     */
    StatusCode receiveFEPCommand(FEPCommandMessage& command,
                                  autopilot::arinc653::SystemTime timeout);

    // ARINC 653 Timing APIs

    /**
     * @brief Perform ARINC 653 periodic wait
     *
     * Suspends execution until next partition window activation
     *
     * @return Status code indicating success or failure
     */
    StatusCode periodicWait();

    /**
     * @brief Perform ARINC 653 timed wait
     *
     * @param delay_time Wait duration
     * @return Status code indicating success or failure
     */
    StatusCode timedWait(autopilot::arinc653::SystemTime delay_time);

    /**
     * @brief Get remaining budget for current partition
     *
     * @return Remaining execution budget
     */
    autopilot::arinc653::SystemTime getRemainingBudget() const;

    // Health Monitoring APIs

    /**
     * @brief Get partition health status
     *
     * @param partition_type Partition to query
     * @return Health status for specified partition
     */
    FEPPartitionHealthStatus getPartitionHealth(FEPPartitionType partition_type) const;

    /**
     * @brief Get all partition health statuses
     *
     * @return Map of partition health statuses
     */
    std::map<FEPPartitionType, FEPPartitionHealthStatus> getAllPartitionHealth() const;

    /**
     * @brief Register health monitoring callback
     *
     * @param callback Function to call on health status change
     */
    void registerHealthCallback(
        std::function<void(FEPPartitionType, const FEPPartitionHealthStatus&)> callback
    );

    /**
     * @brief Register FCC failure callback
     *
     * Called when FCC failure is detected and FEP isolation begins
     *
     * @param callback Function to call on FCC failure
     */
    void registerFCCFailureCallback(
        std::function<void(const FCCFailureNotification&)> callback
    );

    /**
     * @brief Report application error to ARINC 653 health monitor
     *
     * @param error_code Application error code
     * @param message Error message
     * @return Status code indicating success or failure
     */
    StatusCode reportApplicationError(uint32_t error_code, const std::string& message);

    // Partition Mode Control

    /**
     * @brief Set partition operating mode
     *
     * @param partition_type Partition to modify
     * @param mode Target operating mode
     * @return Status code indicating success or failure
     */
    StatusCode setPartitionMode(FEPPartitionType partition_type,
                                autopilot::arinc653::PartitionOperatingMode mode);

    /**
     * @brief Get current execution context
     *
     * @return Current ARINC 653 execution context
     */
    FEP_ARINC653ExecutionContext getCurrentContext() const;

    // Certification Support

    /**
     * @brief Get certification data for FEP ARINC 653 integration
     *
     * @return Certification data structure
     */
    FEPPartitionCertificationData getCertificationData() const;

    /**
     * @brief Generate DO-178C compliance report for FEP partition integration
     *
     * Includes DR-FEP-04 compliance evidence for independent partition operation
     *
     * @return Formatted compliance report
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Generate DR-FEP-04 specific compliance report
     *
     * Documents FEP protection logic independence from primary autopilot
     *
     * @return DR-FEP-04 compliance report
     */
    std::string generateDRFEP04ComplianceReport() const;

    /**
     * @brief Perform certification verification tests
     *
     * @return True if all tests pass
     */
    bool performCertificationTests();

    /**
     * @brief Verify FEP can operate independently when FCC fails
     *
     * Simulates FCC failure and verifies FEP continues protection
     *
     * @return True if independence test passes
     */
    bool verifyIndependentOperation();

private:
    // Reference to FEP instance
    FlightEnvelopeProtection& fep_;

    // Configuration
    Configuration config_;
    bool initialized_;

    // ARINC 653 partition manager interface
    autopilot::arinc653::IntegratedPartitionManager* partition_manager_;

    // FEP independent watchdog
    std::unique_ptr<WatchdogMonitor> fep_watchdog_;
    FEPWatchdogConfiguration watchdog_config_;
    bool watchdog_initialized_;

    // Partition mappings
    std::map<FEPPartitionType, autopilot::arinc653::PartitionId> partition_map_;

    // Communication ports
    struct PortHandles {
        uint32_t protection_status_port;
        uint32_t sensor_data_port;
        uint32_t command_output_port;
        uint32_t fcc_heartbeat_port;
    };
    std::map<FEPPartitionType, PortHandles> port_handles_;

    // Current execution context
    mutable std::mutex context_mutex_;
    FEP_ARINC653ExecutionContext current_context_;

    // Health monitoring
    std::map<FEPPartitionType, FEPPartitionHealthStatus> partition_health_;
    std::function<void(FEPPartitionType, const FEPPartitionHealthStatus&)> health_callback_;
    std::function<void(const FCCFailureNotification&)> fcc_failure_callback_;

    // FCC isolation state
    std::atomic<bool> fcc_isolation_active_;
    std::atomic<bool> fcc_healthy_;
    std::chrono::steady_clock::time_point last_fcc_heartbeat_;
    uint32_t fcc_failure_count_;
    FEPPartitionIsolationStatus isolation_status_;
    mutable std::mutex isolation_mutex_;

    // Certification data
    mutable std::mutex certification_mutex_;
    FEPPartitionCertificationData certification_data_;

    // Message sequence tracking
    std::atomic<uint32_t> message_sequence_counter_;

    // Thread safety
    mutable std::mutex adapter_mutex_;

    // Internal methods
    StatusCode createPartitions();
    StatusCode createCommunicationPorts();
    StatusCode setupPartitionSchedule();
    StatusCode startPartitions();

    autopilot::arinc653::APEX_Interface* getAPEXInterface(FEPPartitionType partition_type);

    uint32_t calculateMessageChecksum(const void* data, size_t size) const;
    bool verifyMessageChecksum(const void* data, size_t size, uint32_t expected_checksum) const;

    void updatePartitionHealth(FEPPartitionType partition_type);
    void handlePartitionFault(FEPPartitionType partition_type, uint32_t error_code);

    void checkFCCHeartbeat();
    void triggerFCCIsolation(const std::string& reason);
    void resumeFCCCoordination();

    void logCertificationEvent(const std::string& event);

    // Watchdog timeout handler
    void handleWatchdogTimeout();
};

/**
 * @brief FEP watchdog timeout value per SR-FCC-08 requirement applied to FEP
 *
 * FEP independent watchdog uses the same 50ms timeout to detect lockup
 * conditions, but operates independently from FCC watchdog
 */
constexpr uint32_t FEP_WATCHDOG_TIMEOUT_MS = 50;

/**
 * @brief FCC heartbeat timeout for declaring FCC failure
 *
 * If no FCC heartbeat is received within this period, FEP assumes
 * FCC has failed and begins independent operation
 */
constexpr uint32_t FCC_HEARTBEAT_TIMEOUT_MS = 100;

/**
 * @brief Factory function to create FEP ARINC 653 partition adapter
 * @param fep Reference to FlightEnvelopeProtection instance
 * @return Unique pointer to partition adapter
 */
std::unique_ptr<FEP_ARINC653_PartitionAdapter> createFEPPartitionAdapter(
    FlightEnvelopeProtection& fep);

} // namespace ap

AP_REQUIREMENT_TRACE("DR-FEP-04", "FEP ARINC 653 partition adapter implements protection logic independent of primary autopilot with FEP specific partition isolation, independent watchdog timer, and FCC failure survival capability per DO-178C DAL A requirements");

#endif // FEP_ARINC653_PARTITION_ADAPTER_H
