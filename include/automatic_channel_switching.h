#ifndef AUTOMATIC_CHANNEL_SWITCHING_H
#define AUTOMATIC_CHANNEL_SWITCHING_H

#include "ap_types.h"
#include "redundancy_manager.h"
#include "cross_channel_monitor.h"
#include "fault_detector.h"
#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {

/**
 * @brief Channel health information for switching decisions
 */
struct ChannelHealthInfo {
    int channel_id = -1;
    ChannelStatus status = ChannelStatus::FAILED;
    double health_percentage = 0.0;
    Milliseconds last_cycle_time = 0.0;
    int recent_fault_count = 0;
};

/**
 * @brief Urgency levels for channel switching
 */
enum class SwitchUrgency {
    LOW,        // Switch when convenient
    MEDIUM,     // Switch soon
    HIGH,       // Switch as soon as possible
    IMMEDIATE   // Switch immediately (critical)
};

/**
 * @brief Channel switch decision information
 */
struct ChannelSwitchDecision {
    bool switch_required = false;
    int current_primary = -1;
    int current_backup = -1;
    int recommended_primary = -1;
    int recommended_backup = -1;
    std::string reason;
    SwitchUrgency urgency = SwitchUrgency::LOW;
    std::chrono::steady_clock::time_point timestamp;
    Milliseconds evaluation_time_ms = 0.0;
};

/**
 * @brief Channel switch event record
 */
struct ChannelSwitchEvent {
    std::chrono::steady_clock::time_point timestamp;
    int from_channel;
    int to_channel;
    std::string reason;
    SwitchUrgency urgency;
    Milliseconds switch_duration_ms;
    bool success;
};

/**
 * @brief Channel fault history tracking
 */
struct ChannelFaultHistory {
    int total_faults = 0;
    int consecutive_faults = 0;
    int critical_faults = 0;
    int major_faults = 0;
    std::chrono::steady_clock::time_point last_fault_time;
};

/**
 * @brief Channel switching criteria configuration
 */
struct ChannelSwitchCriteria {
    double max_command_deviation;         // Maximum control command deviation
    double max_sensor_discrepancy;        // Maximum sensor discrepancy
    double min_channel_health;            // Minimum health percentage
    int max_consecutive_faults;           // Maximum consecutive faults before switch
    Milliseconds min_time_between_switches_ms;  // Minimum time between switches
    Milliseconds fault_detection_window_ms;     // Window for fault detection
};

/**
 * @brief Channel switching statistics
 */
struct ChannelSwitchStatistics {
    uint64_t total_switches;
    uint64_t switches_within_100ms;
    uint64_t switches_exceeding_100ms;
    double average_switch_time_ms;
    double max_switch_time_ms;
    int current_primary_channel;
    int current_backup_channel;
    Milliseconds time_since_last_switch_ms;
};

/**
 * @brief Automatic channel switching system for FCC redundancy
 * 
 * Implements automatic channel failover logic that detects channel
 * faults and switches to healthy backup channels within 100ms as
 * required by DO-178C specifications.
 * 
 * Features:
 * - Continuous channel health monitoring
 * - Fault detection and accumulation tracking
 * - Automatic failover decision making
 * - Bumpless transfer coordination
 * - Switch timing validation (100ms requirement)
 * - Switch history and statistics tracking
 * 
 * Requirements addressed:
 * - FCC-3.2: Detect faults and switch to fallback mode within 100ms
 * - FCC-3.3: Ensure healthy channels continue without disruption
 * 
 * DAL: A (critical for flight safety)
 */
class AutomaticChannelSwitching {
public:
    AutomaticChannelSwitching();
    ~AutomaticChannelSwitching() = default;
    
    /**
     * @brief Initialize the automatic switching system
     * @param num_channels Number of channels in the system
     * @return Status code indicating success or failure
     */
    StatusCode initialize(int num_channels);
    
    /**
     * @brief Evaluate if a channel switch is needed
     * @param channel_info Current health info for all channels
     * @param commands Recent control commands from all channels
     * @param comparison_result Cross-channel comparison results
     * @return Channel switch decision
     */
    ChannelSwitchDecision evaluateChannelSwitch(
        const std::vector<ChannelHealthInfo>& channel_info,
        const std::vector<ControlCommands>& commands,
        const CrossChannelComparisonResult& comparison_result);
    
    /**
     * @brief Execute a channel switch based on decision
     * @param decision Switch decision from evaluation
     * @param switch_callback Function to perform actual switch
     * @return Status code indicating success or failure
     * 
     * The switch_callback should implement the actual channel
     * switching logic and return true if successful.
     */
    StatusCode executeChannelSwitch(
        const ChannelSwitchDecision& decision,
        std::function<bool(int from_channel, int to_channel)> switch_callback);
    
    /**
     * @brief Record a channel fault for tracking
     * @param channel_id Channel that experienced the fault
     * @param severity Fault severity level
     * @param fault_description Description of the fault
     */
    void recordChannelFault(int channel_id, FaultSeverity severity,
                           const std::string& fault_description);
    
    /**
     * @brief Get channel switching statistics
     * @return Current statistics
     */
    ChannelSwitchStatistics getStatistics() const;
    
    /**
     * @brief Get switch history
     * @return Vector of recent switch events
     */
    std::vector<ChannelSwitchEvent> getSwitchHistory() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return switch_history_;
    }
    
    /**
     * @brief Enable/disable automatic switching
     * @param enabled True to enable, false to disable
     */
    void setSwitchingEnabled(bool enabled) {
        switching_enabled_ = enabled;
    }
    
    /**
     * @brief Check if automatic switching is enabled
     * @return True if enabled, false otherwise
     */
    bool isSwitchingEnabled() const {
        return switching_enabled_;
    }
    
    /**
     * @brief Set channel switching criteria
     * @param criteria New criteria configuration
     */
    void setSwitchingCriteria(const ChannelSwitchCriteria& criteria);
    
    /**
     * @brief Get current switching criteria
     * @return Current criteria configuration
     */
    ChannelSwitchCriteria getSwitchingCriteria() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return criteria_;
    }
    
    /**
     * @brief Get current primary channel
     * @return Primary channel ID
     */
    int getPrimaryChannel() const {
        return active_primary_channel_;
    }
    
    /**
     * @brief Get current backup channel
     * @return Backup channel ID
     */
    int getBackupChannel() const {
        return active_backup_channel_;
    }

private:
    /**
     * @brief Evaluate if a channel is healthy enough to remain active
     * @param channel_id Channel to evaluate
     * @param channel_info Current channel information
     * @return True if channel is unhealthy, false if healthy
     */
    bool evaluateChannelHealth(int channel_id, 
                              const std::vector<ChannelHealthInfo>& channel_info);

    const ChannelHealthInfo* findChannelInfo(
        int channel_id,
        const std::vector<ChannelHealthInfo>& channel_info) const;
    
    /**
     * @brief Update internal channel health tracking
     * @param channel_info Current channel information
     * @param comparison_result Cross-channel comparison results
     */
    void updateChannelHealth(const std::vector<ChannelHealthInfo>& channel_info,
                           const CrossChannelComparisonResult& comparison_result);
    
    /**
     * @brief Find the best healthy channel to switch to
     * @param channel_info Current channel information
     * @param exclude_channel Channel to exclude from selection
     * @return Best channel ID or -1 if none available
     */
    int findBestHealthyChannel(const std::vector<ChannelHealthInfo>& channel_info,
                              int exclude_channel);
    
    /**
     * @brief Find the second best channel for backup
     * @param channel_info Current channel information
     * @param best_channel Already selected best channel
     * @return Second best channel ID or -1 if none available
     */
    int findSecondBestChannel(const std::vector<ChannelHealthInfo>& channel_info,
                             int best_channel);
    
    /**
     * @brief Determine the reason for switching from a channel
     * @param channel_id Channel being switched from
     * @param channel_info Current channel information
     * @return Human-readable switch reason
     */
    std::string determineSwitchReason(int channel_id,
                                     const std::vector<ChannelHealthInfo>& channel_info);
    
    /**
     * @brief Determine the urgency of a channel switch
     * @param channel_id Channel being evaluated
     * @param channel_info Current channel information
     * @return Switch urgency level
     */
    SwitchUrgency determineSwitchUrgency(int channel_id,
                                        const std::vector<ChannelHealthInfo>& channel_info);
    
    // Configuration
    std::atomic<bool> switching_enabled_;
    ChannelSwitchCriteria criteria_;
    int num_channels_ = 0;
    
    // Active channel tracking
    std::atomic<int> active_primary_channel_;
    std::atomic<int> active_backup_channel_;
    
    // Channel health and fault tracking
    mutable std::mutex mutex_;
    std::unordered_map<int, double> channel_health_;
    std::unordered_map<int, ChannelFaultHistory> channel_fault_history_;
    
    // Switch history
    static constexpr size_t MAX_SWITCH_HISTORY = 100;
    std::vector<ChannelSwitchEvent> switch_history_;
    std::chrono::steady_clock::time_point last_switch_time_;
    std::atomic<uint64_t> switch_count_;
    
    // Fault tracking
    std::atomic<int> consecutive_fault_count_;
};

} // namespace ap

#endif // AUTOMATIC_CHANNEL_SWITCHING_H
