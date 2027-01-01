#ifndef AFD_ARINC653_PARTITION_ADAPTER_H
#define AFD_ARINC653_PARTITION_ADAPTER_H

#include "ap_types.h"
#include "autopilot_flight_director.h"
#include "arinc653_partition_manager.h"
#include "certification.h"
#include <array>
#include <condition_variable>
#include <memory>
#include <map>
#include <mutex>
#include <functional>
#include <chrono>
#include <atomic>
#include <thread>
#include <vector>

namespace ap {

/**
 * @brief ARINC 653 partition types for AFD functions
 *
 * Maps AFD logical partitions to ARINC 653 partition identifiers
 * for IMA platform integration per DR-AFDM-03
 */
enum class AFDPartitionType : uint32_t {
    MODE_MANAGEMENT = 1,          // Mode transitions and state machine (DAL B)
    FLIGHT_DIRECTOR_GUIDANCE = 2, // Flight director cue computation (DAL B)
    ANNUNCIATION = 3,             // Mode display and alerts (DAL C)
    FMS_INTERFACE = 4,            // FMS data processing (DAL B)
    PILOT_INPUT = 5               // Pilot override detection (DAL A)
};

/**
 * @brief ARINC 653 port configuration for AFD inter-partition communication
 */
struct AFDPortConfiguration {
    std::string port_name;
    autopilot::arinc653::PortDirection direction;
    uint32_t max_message_size;
    autopilot::arinc653::SystemTime refresh_period;
    autopilot::arinc653::SystemTime validity_duration;
    bool is_queuing_port;
    uint32_t max_nb_messages;  // Only for queuing ports
};

/**
 * @brief Mode command message for ARINC 653 inter-partition communication
 *
 * Used to send mode engagement commands between partitions via
 * ARINC 653 queuing ports
 */
struct ModeCommandMessage {
    AutopilotMode requested_mode;
    uint32_t source_partition_id;
    uint32_t sequence_number;
    std::chrono::steady_clock::time_point timestamp;
    bool requires_acknowledgment;
    uint32_t priority;
    uint32_t checksum;
};

/**
 * @brief Mode status message for ARINC 653 inter-partition communication
 *
 * Used to broadcast current mode status via ARINC 653 sampling ports
 */
struct AFDModeStatusMessage {
    AutopilotMode current_mode = AutopilotMode::NONE;
    AutopilotMode armed_mode = AutopilotMode::NONE;
    AutopilotMode active_lateral_mode = AutopilotMode::NONE;
    AutopilotMode active_vertical_mode = AutopilotMode::NONE;
    AutopilotMode armed_lateral_mode = AutopilotMode::NONE;
    AutopilotMode armed_vertical_mode = AutopilotMode::NONE;
    FlightPhase current_phase = FlightPhase::TAXI;
    bool autopilot_engaged = false;
    bool flight_director_active = false;
    bool mode_transition_in_progress = false;
    std::chrono::steady_clock::time_point last_update{};
    uint32_t sequence_number = 0U;
    uint32_t checksum = 0U;
};

/**
 * @brief Aircraft state message for ARINC 653 inter-partition communication
 *
 * Used to share validated aircraft state between partitions
 */
struct AircraftStateMessage {
    double altitude_ft;
    double airspeed_kts;
    double heading_deg;
    double pitch_deg;
    double roll_deg;
    double vertical_speed_fpm;
    double aoa_deg;
    bool data_valid;
    std::chrono::steady_clock::time_point timestamp;
    uint32_t checksum;
};

/**
 * @brief ARINC 653 execution context for AFD partition-aware operations
 */
struct ARINC653ExecutionContext {
    AFDPartitionType partition_type{AFDPartitionType::MODE_MANAGEMENT};
    autopilot::arinc653::PartitionId arinc_partition_id{0U};
    autopilot::arinc653::ProcessId process_id{0U};
    autopilot::arinc653::SystemTime budget_remaining{};
    autopilot::arinc653::PartitionOperatingMode operating_mode{
        autopilot::arinc653::PartitionOperatingMode::IDLE};
    bool is_active{false};
    std::chrono::steady_clock::time_point activation_time{};
};

/**
 * @brief ARINC 653 partition health status for AFD
 */
struct AFDPartitionHealthStatus {
    AFDPartitionType partition_type;
    autopilot::arinc653::PartitionMetrics metrics{};
    bool is_healthy;
    uint32_t consecutive_deadline_misses;
    uint32_t consecutive_budget_overruns;
    std::chrono::steady_clock::time_point last_execution;
    std::string status_message;
};

/**
 * @brief Certification data for ARINC 653 partition integration
 */
struct AFDPartitionCertificationData {
    bool arinc653_mode_enabled{false};
    uint32_t total_partition_switches{0U};
    uint32_t total_budget_overruns{0U};
    uint32_t total_deadline_misses{0U};
    uint32_t inter_partition_messages_sent{0U};
    uint32_t inter_partition_messages_received{0U};
    uint32_t message_integrity_failures{0U};
    std::vector<std::string> verification_logs;
    std::chrono::steady_clock::time_point initialization_time{};
    std::chrono::steady_clock::time_point last_certification_check{};
};

/**
 * @brief ARINC 653 Partition Adapter for Autopilot Flight Director
 *
 * Provides integration between the AFD module and ARINC 653 partition
 * APIs when hosted on Integrated Modular Avionics (IMA) platforms.
 *
 * This adapter implements DR-AFDM-03 requirement:
 * "The system shall implement software partitioning per ARINC 653
 *  if hosted on integrated modular avionics"
 *
 * Key Features:
 * - ARINC 653 APEX interface integration
 * - Partition-aware execution of AFD functions
 * - Inter-partition communication via sampling and queuing ports
 * - Temporal and spatial partitioning enforcement
 * - Health monitoring and fault detection
 * - DO-178C DAL B compliance evidence generation
 *
 * DAL: B (hazardous failure condition) - partitioning failures affect
 *      mode management integrity
 */
class AFD_ARINC653_PartitionAdapter {
public:
    /**
     * @brief Configuration for ARINC 653 partition adapter
     */
    struct Configuration {
        bool enable_arinc653_mode;
        bool enable_temporal_partitioning;
        bool enable_spatial_partitioning;
        bool enable_health_monitoring;
        autopilot::arinc653::SystemTime major_frame_duration;
        autopilot::arinc653::SystemTime mode_management_budget;
        autopilot::arinc653::SystemTime flight_director_budget;
        autopilot::arinc653::SystemTime annunciation_budget;
        uint32_t max_consecutive_deadline_misses;
        uint32_t message_validity_ms;
    };

    /**
     * @brief Construct ARINC 653 partition adapter
     * @param afd Reference to AutopilotFlightDirector instance
     */
    explicit AFD_ARINC653_PartitionAdapter(AutopilotFlightDirector& afd);

    ~AFD_ARINC653_PartitionAdapter();

    /**
     * @brief Initialize ARINC 653 partition integration
     * @param config Adapter configuration
     * @return Status code indicating success or failure
     */
    StatusCode initialize(const Configuration& config);

    /**
     * @brief Shutdown ARINC 653 partition integration
     * @return Status code indicating success or failure
     */
    StatusCode shutdown();

    /**
     * @brief Check if ARINC 653 mode is enabled
     * @return True if ARINC 653 mode is active
     */
    bool isARINC653ModeEnabled() const;

    // Partition-Aware Execution APIs

    /**
     * @brief Execute mode engagement within ARINC 653 partition context
     *
     * Executes mode engagement within the MODE_MANAGEMENT partition
     * using ARINC 653 APEX services. Ensures temporal isolation and
     * budget enforcement.
     *
     * @param mode Mode to engage
     * @return Status code indicating success or failure
     */
    StatusCode executeModeEngagementPartitioned(AutopilotMode mode);

    /**
     * @brief Execute mode transition within ARINC 653 partition context
     *
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @return Status code indicating success or failure
     */
    StatusCode executeModeTransitionPartitioned(AutopilotMode from_mode,
                                                AutopilotMode to_mode);

    /**
     * @brief Execute pilot override processing within ARINC 653 partition
     *
     * Executes within PILOT_INPUT partition with highest criticality
     *
     * @param pilot_input Current pilot control inputs
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode executePilotOverridePartitioned(const ControlCommands& pilot_input,
                                               const AircraftState& aircraft_state);

    /**
     * @brief Execute flight director guidance computation within partition
     *
     * @param aircraft_state Current aircraft state
     * @param guidance_output Output guidance commands
     * @return Status code indicating success or failure
     */
    StatusCode executeFlightDirectorGuidancePartitioned(const AircraftState& aircraft_state,
                                                        ControlCommands& guidance_output);

    /**
     * @brief Execute annunciation update within ARINC 653 partition
     *
     * @param mode Mode to annunciate
     * @param active Whether mode is active
     * @param armed Whether mode is armed
     * @return Status code indicating success or failure
     */
    StatusCode executeAnnunciationPartitioned(AutopilotMode mode,
                                              bool active,
                                              bool armed);

    // Inter-Partition Communication APIs

    /**
     * @brief Send mode command via ARINC 653 queuing port
     *
     * @param command Mode command message
     * @param timeout Maximum wait time
     * @return Status code indicating success or failure
     */
    StatusCode sendModeCommand(const ModeCommandMessage& command,
                               autopilot::arinc653::SystemTime timeout);

    /**
     * @brief Receive mode command via ARINC 653 queuing port
     *
     * @param command Output mode command message
     * @param timeout Maximum wait time
     * @return Status code indicating success or failure
     */
    StatusCode receiveModeCommand(ModeCommandMessage& command,
                                  autopilot::arinc653::SystemTime timeout);

    /**
     * @brief Write mode status to ARINC 653 sampling port
     *
     * @param status Mode status message
     * @return Status code indicating success or failure
     */
    StatusCode writeModeStatus(const AFDModeStatusMessage& status);

    /**
     * @brief Read mode status from ARINC 653 sampling port
     *
     * @param status Output mode status message
     * @param validity Output validity flag
     * @return Status code indicating success or failure
     */
    StatusCode readModeStatus(AFDModeStatusMessage& status, bool& validity);

    /**
     * @brief Write aircraft state to ARINC 653 sampling port
     *
     * @param state Aircraft state message
     * @return Status code indicating success or failure
     */
    StatusCode writeAircraftState(const AircraftStateMessage& state);

    /**
     * @brief Read aircraft state from ARINC 653 sampling port
     *
     * @param state Output aircraft state message
     * @param validity Output validity flag
     * @return Status code indicating success or failure
     */
    StatusCode readAircraftState(AircraftStateMessage& state, bool& validity);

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

    /**
     * @brief Replenish partition budget (for sporadic processing)
     *
     * @param budget_time Budget to replenish
     * @return Status code indicating success or failure
     */
    StatusCode replenishBudget(autopilot::arinc653::SystemTime budget_time);

    // Health Monitoring APIs

    /**
     * @brief Get partition health status
     *
     * @param partition_type Partition to query
     * @return Health status for specified partition
     */
    AFDPartitionHealthStatus getPartitionHealth(AFDPartitionType partition_type) const;

    /**
     * @brief Get all partition health statuses
     *
     * @return Map of partition health statuses
     */
    std::map<AFDPartitionType, AFDPartitionHealthStatus> getAllPartitionHealth() const;

    /**
     * @brief Register health monitoring callback
     *
     * @param callback Function to call on health status change
     */
    void registerHealthCallback(
        std::function<void(AFDPartitionType, const AFDPartitionHealthStatus&)> callback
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
    StatusCode setPartitionMode(AFDPartitionType partition_type,
                                autopilot::arinc653::PartitionOperatingMode mode);

    /**
     * @brief Get current execution context
     *
     * @return Current ARINC 653 execution context
     */
    ARINC653ExecutionContext getCurrentContext() const;

    // Certification Support

    /**
     * @brief Get certification data for ARINC 653 integration
     *
     * @return Certification data structure
     */
    AFDPartitionCertificationData getCertificationData() const;

    /**
     * @brief Generate DO-178C compliance report for ARINC 653 integration
     *
     * @return Formatted compliance report
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Perform certification verification tests
     *
     * @return True if all tests pass
     */
    bool performCertificationTests();

private:
    friend class AutopilotFlightDirector;
    StatusCode publishCockpitModeStatus(const AutopilotState& state);
    StatusCode executePartitioned(
        AFDPartitionType partition_type,
        const std::function<StatusCode()>& callback);

    // Reference to AFD instance
    AutopilotFlightDirector& afd_;

    // Configuration
    Configuration config_;
    bool initialized_;
    std::atomic<bool> arinc653_mode_enabled_{false};

    // ARINC 653 components
    std::unique_ptr<autopilot::arinc653::PartitionManager> partition_manager_;

    // Partition mappings
    std::map<AFDPartitionType, autopilot::arinc653::PartitionId> partition_map_;

    // Communication ports
    struct PortHandles {
        uint32_t mode_command_port;
        uint32_t mode_status_port;
        uint32_t aircraft_state_port;
        uint32_t guidance_command_port;
    };
    std::map<AFDPartitionType, PortHandles> port_handles_;

    // Current execution context
    mutable std::mutex context_mutex_;
    std::map<std::thread::id, std::vector<ARINC653ExecutionContext>> active_contexts_;

    // Health monitoring
    std::map<AFDPartitionType, AFDPartitionHealthStatus> partition_health_;
    std::function<void(AFDPartitionType, const AFDPartitionHealthStatus&)> health_callback_;

    // Certification data
    mutable std::mutex certification_mutex_;
    AFDPartitionCertificationData certification_data_;

    // Message sequence tracking
    std::atomic<uint32_t> message_sequence_counter_;

    // Thread safety
    mutable std::mutex adapter_mutex_;
    std::condition_variable executions_finished_;
    std::array<std::mutex, 5> partition_execution_mutexes_;
    std::size_t active_executions_{0U};
    bool shutting_down_{false};

    // Internal methods
    StatusCode createPartitions();
    StatusCode createCommunicationPorts();
    StatusCode setupPartitionSchedule();
    StatusCode startPartitions();

    autopilot::arinc653::APEX_Interface* getAPEXInterface(AFDPartitionType partition_type);

    uint32_t calculateMessageChecksum(const void* data, size_t size) const;
    bool verifyMessageChecksum(const void* data, size_t size, uint32_t expected_checksum) const;

    void updatePartitionHealth(AFDPartitionType partition_type,
                               autopilot::arinc653::SystemTime execution_time,
                               autopilot::arinc653::SystemTime execution_budget,
                               bool callback_failed);
    void handlePartitionFault(AFDPartitionType partition_type, uint32_t error_code);

    void logCertificationEvent(const std::string& event);

    static LogicalPartitionManager::PartitionId logicalPartitionFor(AFDPartitionType type);

    autopilot::arinc653::PartitionId mapAFDToARINCPartition(
        AFDPartitionType afd_type) const;
};

} // namespace ap

// DO-178C requirement traceability annotations for SR-AFDM-02
AP_REQUIREMENT_TRACE("SR-AFDM-02", "ARINC 653 partition adapter implements spatial and temporal partitioning to prevent unauthorized interference from lower criticality functions per DO-178C when hosted on IMA platforms");

#endif // AFD_ARINC653_PARTITION_ADAPTER_H
