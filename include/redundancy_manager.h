#ifndef REDUNDANCY_MANAGER_H
#define REDUNDANCY_MANAGER_H

#include "ap_types.h"
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>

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
 * DAL: A (catastrophic failure condition)
 */
class FCCChannel {
public:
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

private:
    int channel_id_;
    ChannelStatus status_;
    ControlCommands last_commands_;
    std::mutex mutex_;
};

/**
 * @brief Manager for redundant channels in the FCC
 * 
 * Implements cross-checking and failover logic as per section 1.3
 * 
 * DAL: A (catastrophic failure condition)
 */
class RedundancyManager {
public:
    RedundancyManager();
    ~RedundancyManager() = default;
    
    /**
     * @brief Initialize the redundancy manager
     * @param num_channels Number of redundant channels to manage
     * @return Status code indicating success or failure
     */
    StatusCode initialize(int num_channels = 2);
    
    /**
     * @brief Process sensor data on all channels and select the best output
     * @param sensor_data Input sensor data
     * @param mode Current autopilot mode
     * @return Selected control commands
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
     * @return true if cross-check passes, false otherwise
     */
    bool crossCheckCommands(const std::vector<ControlCommands>& commands);
    
    /**
     * @brief Select the best control commands from available channels
     * @param commands Vector of control commands from each channel
     * @return Selected control commands
     */
    ControlCommands selectBestCommands(const std::vector<ControlCommands>& commands);
    
    /**
     * @brief Detects channel failures based on command comparison
     * @param commands Vector of control commands from each channel
     */
    void detectChannelFailures(const std::vector<ControlCommands>& commands);

    std::vector<std::unique_ptr<FCCChannel>> channels_;
    mutable std::mutex mutex_;
    int active_channel_id_;
    std::chrono::steady_clock::time_point last_switch_time_;
};

} // namespace ap

#endif // REDUNDANCY_MANAGER_H