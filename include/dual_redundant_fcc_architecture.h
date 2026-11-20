#ifndef DUAL_REDUNDANT_FCC_ARCHITECTURE_H
#define DUAL_REDUNDANT_FCC_ARCHITECTURE_H

#include "ap_types.h"
#include "redundancy_manager.h"
#include "cross_channel_monitor.h"
#include "channel_synchronization.h"
#include "automatic_channel_switching.h"
#include <memory>
#include <atomic>
#include <chrono>
#include <vector>
#include <mutex>
#include <condition_variable>

namespace ap {

/**
 * @brief Configuration for dual-redundant FCC operation
 */
struct DualRedundantConfig {
    bool require_independent_physical_channels = false;
    bool enable_hot_standby = true;          // Enable hot standby mode
    bool enable_cross_monitoring = true;     // Enable continuous cross-channel monitoring
    bool enable_predictive_health = true;    // Enable predictive health monitoring
    Milliseconds sync_period_ms = 10.0;      // Synchronization period
    Milliseconds health_check_period_ms = 50.0;  // Health check period
    double command_deviation_threshold = 0.02;   // 2% command deviation threshold
    double sensor_mismatch_threshold = 0.05;     // 5% sensor mismatch threshold
    Milliseconds max_failover_time_ms = 100.0;  // Maximum failover time
    Milliseconds transient_suppression_ms = 50.0;  // Transient suppression duration
    AircraftConfiguration aircraft_config;
    std::vector<FCCPhysicalChannelConfiguration> physical_channels;
};

/**
 * @brief Channel operational mode
 */
enum class ChannelMode {
    PRIMARY,        // Primary active channel
    HOT_STANDBY,    // Hot standby (ready to take over)
    COLD_STANDBY,   // Cold standby (not actively processing)
    MONITOR_ONLY,   // Monitoring mode only
    MAINTENANCE     // Maintenance mode
};

/**
 * @brief Input data validation result
 */
struct InputValidationResult {
    bool valid = true;
    std::vector<std::string> validation_errors;
    double confidence_score = 1.0;  // 0.0 to 1.0
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Channel health prediction
 */
struct HealthPrediction {
    double predicted_health_1min = 100.0;
    double predicted_health_5min = 100.0;
    double predicted_health_15min = 100.0;
    double failure_probability = 0.0;
    std::string degradation_reason;
    std::chrono::steady_clock::time_point prediction_time;
};

/**
 * @brief Dual-redundant channel state
 */
struct DualChannelState {
    ChannelMode primary_mode = ChannelMode::PRIMARY;
    ChannelMode secondary_mode = ChannelMode::HOT_STANDBY;
    bool channels_synchronized = false;
    Milliseconds sync_latency_ms = 0.0;
    double command_agreement = 1.0;  // 0.0 to 1.0
    std::chrono::steady_clock::time_point last_sync_time;
};

/**
 * @brief Enhanced dual-redundant FCC channel architecture
 *
 * Implements a robust dual-redundant flight control computer architecture
 * with comprehensive cross-channel monitoring, voting mechanisms, and
 * automatic failover capabilities as per DO-178C DAL A requirements.
 *
 * Key features:
 * - Hot standby operation with continuous synchronization
 * - Input data validation and mismatch detection
 * - Byzantine fault-tolerant voting mechanism
 * - Predictive health monitoring
 * - Transient disruption mitigation
 * - Sub-100ms automatic failover
 *
 * Requirements addressed:
 * - FCC-1.3.1: Dual-redundant channel architecture
 * - FCC-1.3.2: Cross-check logic and voting mechanisms
 * - FCC-1.3.3: Automatic switchover within 100ms
 * - FCC-1.3.4: Input data mismatch detection
 * - FCC-1.3.5: Transient disruption mitigation
 *
 * DAL: A (catastrophic failure condition)
 */
class DualRedundantFCCArchitecture {
public:
    /**
     * @brief Constructor
     * @param config Configuration for dual-redundant operation
     */
    explicit DualRedundantFCCArchitecture(const DualRedundantConfig& config);

    ~DualRedundantFCCArchitecture();

    void setAircraftConfiguration(const AircraftConfiguration& config);
    AircraftConfiguration getAircraftConfiguration() const;

    std::shared_ptr<const PhysicalChannelSeparation> getChannelSeparation() const;

    bool hasIndependentPhysicalChannels() const;

    bool getChannelInputSnapshot(int channel_id,
                                 SensorData& sensor_data,
                                 uint64_t& input_sequence) const;

    /**
     * @brief Initialize the dual-redundant architecture
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Shutdown the dual-redundant architecture
     * @return Status code
     */
    StatusCode shutdown();

    /**
     * @brief Process sensor data through both channels with voting
     * @param sensor_data Input sensor data
     * @param mode Current autopilot mode
     * @return Voted control commands
     */
    ControlCommands processSensorData(const SensorData& sensor_data,
                                     AutopilotMode mode);

    /**
     * @brief Validate input data for consistency and correctness
     * @param sensor_data Sensor data to validate
     * @return Validation result
     */
    InputValidationResult validateInputData(const SensorData& sensor_data);

    /**
     * @brief Get current dual channel state
     * @return Current state of both channels
     */
    DualChannelState getChannelState() const;

    /**
     * @brief Get health prediction for channels
     * @param channel_id Channel ID (0 or 1)
     * @return Health prediction
     */
    HealthPrediction getHealthPrediction(int channel_id) const;

    /**
     * @brief Force a manual channel switchover for testing
     * @return true if switchover successful
     */
    bool forceManualSwitchover();

    /**
     * @brief Run built-in test on the architecture
     * @return true if all tests pass
     */
    bool runBuiltInTest();

    /**
     * @brief Check if system is operating in degraded mode
     * @return true if degraded (single channel)
     */
    bool isDegraded() const { return degraded_mode_; }

    /**
     * @brief Get comprehensive system health report
     * @return Formatted health report string
     */
    std::string getHealthReport() const;

private:
    /**
     * @brief Process data on primary channel
     * @param sensor_data Input sensor data
     * @param mode Autopilot mode
     * @return Control commands from primary
     */
    ControlCommands processPrimaryChannel(const SensorData& sensor_data,
                                         AutopilotMode mode);

    /**
     * @brief Process data on secondary channel
     * @param sensor_data Input sensor data
     * @param mode Autopilot mode
     * @return Control commands from secondary
     */
    ControlCommands processSecondaryChannel(const SensorData& sensor_data,
                                           AutopilotMode mode);

    /**
     * @brief Perform cross-channel data validation
     * @param primary_data Primary channel data
     * @param secondary_data Secondary channel data
     * @return true if data matches within tolerance
     */
    bool crossValidateChannelData(const CrossChannelData& primary_data,
                                 const CrossChannelData& secondary_data);

    /**
     * @brief Apply voting logic to select control commands
     * @param primary_cmds Commands from primary channel
     * @param secondary_cmds Commands from secondary channel
     * @param primary_valid Primary channel validity
     * @param secondary_valid Secondary channel validity
     * @return Selected control commands
     */
    ControlCommands applyVotingLogic(const ControlCommands& primary_cmds,
                                    const ControlCommands& secondary_cmds,
                                    bool primary_valid,
                                    bool secondary_valid);

    /**
     * @brief Monitor channel health and predict failures
     */
    void monitorChannelHealth();

    /**
     * @brief Synchronize channel states
     */
    void synchronizeChannels();

    /**
     * @brief Handle automatic channel switchover
     * @param reason Reason for switchover
     * @return true if switchover successful
     */
    bool performAutomaticSwitchover(const std::string& reason);

    /**
     * @brief Detect input data mismatches between channels
     * @param primary_sensor Primary channel sensor data
     * @param secondary_sensor Secondary channel sensor data
     * @return Vector of detected mismatches
     */
    std::vector<std::string> detectInputMismatches(
        const SensorData& primary_sensor,
        const SensorData& secondary_sensor);

    /**
     * @brief Apply transient suppression during switchover
     * @param from_cmds Commands from old channel
     * @param to_cmds Commands from new channel
     * @param progress Switchover progress (0.0 to 1.0)
     * @return Smoothed control commands
     */
    ControlCommands applyTransientSuppression(const ControlCommands& from_cmds,
                                             const ControlCommands& to_cmds,
                                             double progress);

    /**
     * @brief Health monitoring thread function
     */
    void healthMonitoringThread();

    /**
     * @brief Synchronization thread function
     */
    void synchronizationThread();

    /**
     * @brief Convert channel status to string representation
     * @param status Channel status enum value
     * @return String representation of the status
     */
    std::string channelStatusToString(ChannelStatus status) const;

    // Configuration
    DualRedundantConfig config_;
    mutable std::mutex aircraft_configuration_mutex_;

    // Core components
    std::unique_ptr<RedundancyManager> redundancy_manager_;
    std::unique_ptr<CrossChannelMonitor> cross_channel_monitor_;
    std::unique_ptr<ChannelSynchronization> channel_sync_;
    std::unique_ptr<AutomaticChannelSwitching> auto_switching_;

    // Channel state
    std::atomic<bool> initialized_;
    std::atomic<bool> degraded_mode_;
    std::atomic<int> primary_channel_id_;
    std::atomic<int> secondary_channel_id_;

    // Health predictions
    mutable std::mutex health_mutex_;
    std::array<HealthPrediction, 2> health_predictions_;

    // Input validation
    std::chrono::steady_clock::time_point last_validation_time_;
    InputValidationResult last_validation_result_;

    // Synchronization state
    DualChannelState channel_state_;
    std::chrono::steady_clock::time_point last_sync_time_;

    // Threading
    std::atomic<bool> shutdown_requested_;
    std::unique_ptr<std::thread> health_monitor_thread_;
    std::unique_ptr<std::thread> sync_thread_;
    std::condition_variable health_cv_;
    std::condition_variable sync_cv_;

    // Switchover state
    std::atomic<bool> switchover_in_progress_;
    std::chrono::steady_clock::time_point switchover_start_time_;
    ControlCommands last_valid_commands_;

    // Statistics
    std::atomic<uint64_t> total_cycles_;
    std::atomic<uint64_t> mismatch_count_;
    std::atomic<uint64_t> switchover_count_;
};

} // namespace ap

// Requirement traceability for DO-178C compliance
AP_REQUIREMENT_TRACE("FCC-1.3.1", "Dual-redundant FCC channel architecture");
AP_REQUIREMENT_TRACE("FCC-1.3.2", "Channel comparison and voting mechanisms");
AP_REQUIREMENT_TRACE("FCC-1.3.3", "Automatic switchover logic");
AP_REQUIREMENT_TRACE("FCC-1.3.4", "Input data mismatch detection");
AP_REQUIREMENT_TRACE("FCC-1.3.5", "Transient disruption mitigation");

#endif // DUAL_REDUNDANT_FCC_ARCHITECTURE_H
