#ifndef REDUNDANCY_MANAGER_H
#define REDUNDANCY_MANAGER_H

#include "ap_types.h"
#include "control_laws.h"
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>
#include <string>

namespace ap {

/**
 * @brief Channel status for redundant channels
 */
enum class ChannelStatus {
    ACTIVE,     // Channel is active and used for control
    STANDBY,    // Channel is in standby mode
    FAILED,     // Channel has failed
    DEGRADED    // Channel is operational but degraded
};

/**
 * @brief Represents a redundant channel in the FCC
 * 
 * Implementation of a single processing channel within a redundant 
 * Flight Control Computer architecture.
 * 
 * DAL: A (catastrophic failure condition)
 */
class FCCChannel {
public:
    /**
     * @brief Constructor
     * @param channel_id Unique identifier for this channel
     */
    FCCChannel(int channel_id);
    ~FCCChannel() = default;
    
    /**
     * @brief Initialize the channel
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Process sensor data and generate control commands
     * @param sensor_data Input sensor data
     * @param mode Current autopilot mode
     * @return Generated control commands
     */
    ControlCommands process(const SensorData& sensor_data, AutopilotMode mode);
    
    /**
     * @brief Get the current channel status
     * @return Channel status
     */
    ChannelStatus getStatus() const;
    
    /**
     * @brief Set the channel status
     * @param status New channel status
     */
    void setStatus(ChannelStatus status);
    
    /**
     * @brief Get the channel ID
     * @return Channel ID
     */
    int getChannelId() const;
    
    /**
     * @brief Get the channel health percentage
     * @return Health percentage (0-100)
     */
    double getHealth() const;
    
    /**
     * @brief Get the last cycle execution time
     * @return Last cycle time in milliseconds
     */
    Milliseconds getLastCycleTime() const;

private:
    /**
     * @brief Validate sensor data for reasonableness
     * @param sensor_data Sensor data to validate
     * @return true if valid, false otherwise
     */
    bool validateSensorData(const SensorData& sensor_data);
    
    /**
     * @brief Validate control commands for reasonableness
     * @param commands Control commands to validate
     * @return true if valid, false otherwise
     */
    bool validateCommands(const ControlCommands& commands);
    
    /**
     * @brief Degrade the channel health
     * @param amount Amount to degrade (percentage points)
     */
    void degradeHealth(double amount);
    
    /**
     * @brief Improve the channel health
     * @param amount Amount to improve (percentage points)
     */
    void improveHealth(double amount);
    
    /**
     * @brief Convert channel status to string
     * @param status Channel status to convert
     * @return String representation
     */
    std::string channelStatusToString(ChannelStatus status) const;

    // Channel identification
    int channel_id_;
    ChannelStatus status_;
    
    // Channel health and performance metrics
    double health_percentage_ = 100.0;
    Milliseconds last_cycle_time_ = 0.0;
    
    // Last valid commands (used as fallback)
    ControlCommands last_commands_;
    
    // Channel processing components
    std::unique_ptr<ControlLawManager> control_law_manager_;
    
    // Synchronization
    mutable std::mutex mutex_;
};

/**
 * @brief Manager for redundant channels in the FCC
 * 
 * Implements cross-checking and failover logic as per section 1.3 of the specification.
 * Provides robust redundancy management with triple-channel architecture and voting.
 * 
 * DAL: A (catastrophic failure condition)
 */
class RedundancyManager {
public:
    RedundancyManager();
    ~RedundancyManager() = default;
    
    /**
     * @brief Initialize the redundancy manager
     * @param num_channels Number of redundant channels to manage (default 3 for triplex)
     * @return Status code indicating success or failure
     */
    StatusCode initialize(int num_channels = 3);
    
    /**
     * @brief Process sensor data on all channels and select the best output
     * @param sensor_data Input sensor data
     * @param mode Current autopilot mode
     * @return Selected control commands based on voting algorithm
     */
    ControlCommands process(const SensorData& sensor_data, AutopilotMode mode);
    
    /**
     * @brief Get the status of a specific channel
     * @param channel_id Channel ID
     * @return Channel status
     */
    ChannelStatus getChannelStatus(int channel_id) const;
    
    /**
     * @brief Check if the system is operating normally
     * @return true if the system is operating normally, false otherwise
     */
    bool isNormal() const;
    
    /**
     * @brief Get the number of active channels
     * @return Number of active channels
     */
    int getActiveChannelCount() const;

private:
    /**
     * @brief Cross-check control commands from different channels
     * @param commands Vector of control commands from each channel
     * @param active_channels Vector of active channel IDs
     * @return true if cross-check passes, false otherwise
     */
    bool crossCheckCommands(const std::vector<ControlCommands>& commands,
                          const std::vector<int>& active_channels);
    
    /**
     * @brief Perform voting on control commands from available channels
     * @param commands Vector of control commands from each channel
     * @param active_channels Vector of active channel IDs
     * @return Selected control commands based on voting algorithm
     */
    ControlCommands voteOnCommands(const std::vector<ControlCommands>& commands,
                                 const std::vector<int>& active_channels);
    
    /**
     * @brief Detects channel failures based on command comparison
     * @param commands Vector of control commands from each channel
     * @param active_channels Vector of active channel IDs
     */
    void detectChannelFailures(const std::vector<ControlCommands>& commands,
                            const std::vector<int>& active_channels);
    
    /**
     * @brief Update the normal operation status based on channel health
     */
    void updateNormalOperationStatus();
    
    /**
     * @brief Convert channel status to string
     * @param status Channel status to convert
     * @return String representation
     */
    std::string channelStatusToString(ChannelStatus status) const;

    // Managed redundant channels
    std::vector<std::unique_ptr<FCCChannel>> channels_;
    int num_channels_;
    
    // System status
    bool normal_operation_;
    int active_channel_id_;
    
    // Timing
    std::chrono::steady_clock::time_point last_switch_time_;
    
    // Synchronization
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // REDUNDANCY_MANAGER_H