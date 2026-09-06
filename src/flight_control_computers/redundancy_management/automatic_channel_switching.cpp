#include "automatic_channel_switching.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "performance_metrics.h"
#include <algorithm>
#include <chrono>
#include <unordered_set>

namespace ap {

AutomaticChannelSwitching::AutomaticChannelSwitching()
    : switching_enabled_(true),
      active_primary_channel_(-1),
      active_backup_channel_(-1),
      last_switch_time_(std::chrono::steady_clock::now()),
      switch_count_(0),
      consecutive_fault_count_(0) {
    
    // Initialize switching criteria with DO-178C compliant thresholds
    criteria_.max_command_deviation = 0.1;           // 10% max deviation
    criteria_.max_sensor_discrepancy = 0.05;         // 5% sensor discrepancy
    criteria_.min_channel_health = 30.0;             // 30% minimum health
    criteria_.max_consecutive_faults = 3;            // 3 consecutive faults trigger switch
    criteria_.min_time_between_switches_ms = 500.0;  // 500ms minimum between switches
    criteria_.fault_detection_window_ms = 100.0;     // 100ms fault detection window
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Automatic Channel Switching initialized with 100ms fault response");
}

StatusCode AutomaticChannelSwitching::initialize(int num_channels) {
    AP_REQUIREMENT_TRACE("FCC-3.2", "Initialize automatic channel switching within 100ms");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    num_channels_ = num_channels;
    channel_health_.clear();
    channel_fault_history_.clear();
    switch_history_.clear();
    
    // Initialize channel health tracking
    for (int i = 0; i < num_channels; i++) {
        channel_health_[i] = 100.0;  // Start with full health
        channel_fault_history_[i] = ChannelFaultHistory();
    }
    
    // Set initial active channels
    if (num_channels > 0) {
        active_primary_channel_ = 0;
        active_backup_channel_ = (num_channels > 1) ? 1 : -1;
    }
    
    switching_enabled_ = true;
    last_switch_time_ = std::chrono::steady_clock::now();
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Automatic Channel Switching initialized with " + std::to_string(num_channels) + " channels");
    return StatusCode::OK;
}

ChannelSwitchDecision AutomaticChannelSwitching::evaluateChannelSwitch(
    const std::vector<ChannelHealthInfo>& channel_info,
    const std::vector<ControlCommands>& commands,
    const CrossChannelComparisonResult& comparison_result) {
    
    AP_REQUIREMENT_TRACE("FCC-3.2", "Evaluate need for channel switch within 100ms");
    
    auto eval_start = std::chrono::steady_clock::now();
    (void)commands;

    ChannelSwitchDecision decision;
    decision.timestamp = eval_start;
    decision.switch_required = false;
    decision.current_primary = active_primary_channel_;
    decision.current_backup = active_backup_channel_;
    
    if (!switching_enabled_ || channel_info.empty()) {
        return decision;
    }

    std::unordered_set<int> channel_ids;
    for (const auto& info : channel_info) {
        if (!channel_ids.insert(info.channel_id).second) {
            decision.reason = "Duplicate channel identity in health data";
            decision.urgency = SwitchUrgency::IMMEDIATE;
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "Channel switch evaluation rejected duplicate channel identity: " +
                         std::to_string(info.channel_id));
            return decision;
        }
    }
    
    // Update channel health based on latest info
    updateChannelHealth(channel_info, comparison_result);
    
    // Check if current primary channel needs to be switched
    bool primary_unhealthy = evaluateChannelHealth(active_primary_channel_, channel_info);
    
    if (primary_unhealthy) {
        // Find best replacement channel
        int best_channel = findBestHealthyChannel(channel_info, active_primary_channel_);
        
        if (best_channel != -1) {
            // Check if enough time has passed since last switch
            auto now = std::chrono::steady_clock::now();
            auto time_since_last_switch = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - last_switch_time_).count();
            
            if (time_since_last_switch >= criteria_.min_time_between_switches_ms) {
                decision.switch_required = true;
                decision.recommended_primary = best_channel;
                decision.recommended_backup = findSecondBestChannel(channel_info, best_channel);
                decision.reason = determineSwitchReason(active_primary_channel_, channel_info);
                decision.urgency = determineSwitchUrgency(active_primary_channel_, channel_info);
            } else {
                // Too soon to switch again
                decision.reason = "Switch rate limited - too soon after previous switch";
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                              "Channel switch needed but rate limited (" + std::to_string(time_since_last_switch) + "ms since last switch)");
            }
        } else {
            decision.reason = "No healthy replacement channel available";
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                        "Primary channel unhealthy but no replacement available");
        }
    }
    
    // Calculate evaluation time
    auto eval_end = std::chrono::steady_clock::now();
    decision.evaluation_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        eval_end - eval_start).count();
    
    // Verify we met the 100ms requirement
    if (decision.evaluation_time_ms > 100.0) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Channel switch evaluation exceeded 100ms: " + std::to_string(decision.evaluation_time_ms) + "ms");
    }
    
    return decision;
}

StatusCode AutomaticChannelSwitching::executeChannelSwitch(
    const ChannelSwitchDecision& decision,
    std::function<bool(int, int)> switch_callback) {
    
    AP_REQUIREMENT_TRACE("FCC-3.2", "Execute channel switch within 100ms total");
    
    if (!decision.switch_required) {
        return StatusCode::OK;
    }
    
    auto switch_start = std::chrono::steady_clock::now();
    
    // Record switch event
    ChannelSwitchEvent event;
    event.timestamp = switch_start;
    event.from_channel = decision.current_primary;
    event.to_channel = decision.recommended_primary;
    event.reason = decision.reason;
    event.urgency = decision.urgency;
    
    // Execute the switch via callback
    bool switch_success = false;
    if (switch_callback) {
        switch_success = switch_callback(decision.current_primary, decision.recommended_primary);
    }
    
    auto switch_end = std::chrono::steady_clock::now();
    event.switch_duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        switch_end - switch_start).count();
    event.success = switch_success;
    
    if (switch_success) {
        // Update active channels
        std::lock_guard<std::mutex> lock(mutex_);
        active_primary_channel_ = decision.recommended_primary;
        active_backup_channel_ = decision.recommended_backup;
        last_switch_time_ = switch_end;
        switch_count_++;
        
        // Reset fault count for new primary
        channel_fault_history_[active_primary_channel_].consecutive_faults = 0;
        
        // Add to switch history
        switch_history_.push_back(event);
        if (switch_history_.size() > MAX_SWITCH_HISTORY) {
            switch_history_.erase(switch_history_.begin());
        }
        
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   "Channel switch completed: " + std::to_string(event.from_channel) + " -> " +
                   std::to_string(event.to_channel) + " in " + std::to_string(event.switch_duration_ms) + "ms");
    } else {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Channel switch failed: " + std::to_string(event.from_channel) + " -> " +
                    std::to_string(event.to_channel));
    }

    // Verify total operation completed within 100ms
    double total_time_ms = decision.evaluation_time_ms + event.switch_duration_ms;
    if (total_time_ms > 100.0) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Total channel switch time exceeded 100ms: " + std::to_string(total_time_ms) +
                      "ms (eval: " + std::to_string(decision.evaluation_time_ms) + "ms, switch: " +
                      std::to_string(event.switch_duration_ms) + "ms)");
    }

    return switch_success ? StatusCode::OK : StatusCode::ERROR_HARDWARE_FAILURE;
}

void AutomaticChannelSwitching::recordChannelFault(
    int channel_id,
    FaultSeverity severity,
    const std::string& fault_description) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (channel_fault_history_.find(channel_id) == channel_fault_history_.end()) {
        return;
    }
    
    auto& history = channel_fault_history_[channel_id];
    auto now = std::chrono::steady_clock::now();
    
    // Check if this is within the fault detection window
    auto time_since_last = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - history.last_fault_time).count();
    
    if (time_since_last <= criteria_.fault_detection_window_ms) {
        history.consecutive_faults++;
    } else {
        history.consecutive_faults = 1;  // Reset if outside window
    }
    
    history.last_fault_time = now;
    history.total_faults++;
    
    // Track severity counts
    switch (severity) {
        case FaultSeverity::CRITICAL:
            history.critical_faults++;
            break;
        case FaultSeverity::MAJOR:
            history.major_faults++;
            break;
        default:
            break;
    }
    
    // Degrade channel health based on fault severity
    double health_penalty = 0.0;
    switch (severity) {
        case FaultSeverity::CRITICAL:
            health_penalty = 30.0;
            break;
        case FaultSeverity::MAJOR:
            health_penalty = 15.0;
            break;
        case FaultSeverity::CAUTION:
            health_penalty = 5.0;
            break;
        default:
            health_penalty = 2.0;
            break;
    }
    
    channel_health_[channel_id] = std::max(0.0, channel_health_[channel_id] - health_penalty);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "Channel " + std::to_string(channel_id) + " fault recorded: " + fault_description +
               " (severity: " + std::to_string(static_cast<int>(severity)) +
               ", consecutive: " + std::to_string(history.consecutive_faults) +
               ", health: " + std::to_string(channel_health_[channel_id]) + "%)");
}

ChannelSwitchStatistics AutomaticChannelSwitching::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    ChannelSwitchStatistics stats;
    stats.total_switches = switch_count_;
    stats.switches_within_100ms = 0;
    stats.switches_exceeding_100ms = 0;
    stats.average_switch_time_ms = 0.0;
    stats.max_switch_time_ms = 0.0;
    stats.current_primary_channel = active_primary_channel_;
    stats.current_backup_channel = active_backup_channel_;
    
    if (!switch_history_.empty()) {
        double total_time = 0.0;
        for (const auto& event : switch_history_) {
            total_time += event.switch_duration_ms;
            stats.max_switch_time_ms = std::max(stats.max_switch_time_ms, event.switch_duration_ms);
            
            if (event.switch_duration_ms <= 100.0) {
                stats.switches_within_100ms++;
            } else {
                stats.switches_exceeding_100ms++;
            }
        }
        stats.average_switch_time_ms = total_time / switch_history_.size();
    }
    
    // Add time since last switch
    auto now = std::chrono::steady_clock::now();
    stats.time_since_last_switch_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_switch_time_).count();
    
    return stats;
}

void AutomaticChannelSwitching::setSwitchingCriteria(const ChannelSwitchCriteria& criteria) {
    std::lock_guard<std::mutex> lock(mutex_);
    criteria_ = criteria;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Updated channel switching criteria");
}

bool AutomaticChannelSwitching::evaluateChannelHealth(
    int channel_id,
    const std::vector<ChannelHealthInfo>& channel_info) {

    const auto* info = findChannelInfo(channel_id, channel_info);
    if (info == nullptr) {
        return true;  // Invalid channel is unhealthy
    }

    // Check various health criteria
    bool health_too_low = info->health_percentage < criteria_.min_channel_health;
    bool status_failed = (info->status == ChannelStatus::FAILED);
    bool excessive_faults = false;
    
    // Check fault history
    auto fault_it = channel_fault_history_.find(channel_id);
    if (fault_it != channel_fault_history_.end()) {
        excessive_faults = fault_it->second.consecutive_faults >= criteria_.max_consecutive_faults;
    }
    
    return health_too_low || status_failed || excessive_faults;
}

void AutomaticChannelSwitching::updateChannelHealth(
    const std::vector<ChannelHealthInfo>& channel_info,
    const CrossChannelComparisonResult& comparison_result) {

    // Update health based on latest channel info
    for (const auto& info : channel_info) {
        const int channel_id = info.channel_id;
        if (channel_health_.find(channel_id) != channel_health_.end()) {
            // Blend reported health with our tracked health
            double reported_health = info.health_percentage;
            double tracked_health = channel_health_[channel_id];
            channel_health_[channel_id] = 0.7 * reported_health + 0.3 * tracked_health;
        }
    }
    
    // Penalize channels involved in comparison mismatches
    if (!comparison_result.all_channels_agree) {
        for (const auto& pair_result : comparison_result.pair_results) {
            if (!pair_result.channels_agree) {
                // Small penalty for disagreement
                const auto channel_a = channel_health_.find(pair_result.channel_a);
                if (channel_a != channel_health_.end()) {
                    channel_a->second = std::max(0.0, channel_a->second - 2.0);
                }

                const auto channel_b = channel_health_.find(pair_result.channel_b);
                if (channel_b != channel_health_.end()) {
                    channel_b->second = std::max(0.0, channel_b->second - 2.0);
                }
            }
        }
    }
}

int AutomaticChannelSwitching::findBestHealthyChannel(
    const std::vector<ChannelHealthInfo>& channel_info,
    int exclude_channel) {
    
    int best_channel = -1;
    double best_health = 0.0;
    
    for (const auto& info : channel_info) {
        const int channel_id = info.channel_id;
        if (channel_id == exclude_channel) continue;
        
        if (info.status == ChannelStatus::ACTIVE ||
            info.status == ChannelStatus::DEGRADED) {
            
            const auto health_it = channel_health_.find(channel_id);
            if (health_it == channel_health_.end()) {
                continue;
            }
            double health = health_it->second;
            if (health > best_health && health >= criteria_.min_channel_health) {
                best_health = health;
                best_channel = channel_id;
            }
        }
    }
    
    return best_channel;
}

int AutomaticChannelSwitching::findSecondBestChannel(
    const std::vector<ChannelHealthInfo>& channel_info,
    int best_channel) {
    
    int second_best = -1;
    double second_best_health = 0.0;
    
    for (const auto& info : channel_info) {
        const int channel_id = info.channel_id;
        if (channel_id == best_channel) continue;
        
        if (info.status == ChannelStatus::ACTIVE ||
            info.status == ChannelStatus::DEGRADED) {
            
            const auto health_it = channel_health_.find(channel_id);
            if (health_it == channel_health_.end()) {
                continue;
            }
            double health = health_it->second;
            if (health > second_best_health) {
                second_best_health = health;
                second_best = channel_id;
            }
        }
    }
    
    return second_best;
}

std::string AutomaticChannelSwitching::determineSwitchReason(
    int channel_id,
    const std::vector<ChannelHealthInfo>& channel_info) {

    const auto* info = findChannelInfo(channel_id, channel_info);
    if (info == nullptr) {
        return "Invalid channel ID";
    }

    if (info->status == ChannelStatus::FAILED) {
        return "Channel failed";
    }

    if (info->health_percentage < criteria_.min_channel_health) {
        return "Channel health below threshold (" + 
               std::to_string(static_cast<int>(info->health_percentage)) + "%)";
    }
    
    auto fault_it = channel_fault_history_.find(channel_id);
    if (fault_it != channel_fault_history_.end()) {
        if (fault_it->second.consecutive_faults >= criteria_.max_consecutive_faults) {
            return "Excessive consecutive faults (" + 
                   std::to_string(fault_it->second.consecutive_faults) + ")";
        }
    }
    
    return "Unknown reason";
}

SwitchUrgency AutomaticChannelSwitching::determineSwitchUrgency(
    int channel_id,
    const std::vector<ChannelHealthInfo>& channel_info) {

    const auto* info = findChannelInfo(channel_id, channel_info);
    if (info == nullptr) {
        return SwitchUrgency::IMMEDIATE;
    }

    // Immediate if channel has failed
    if (info->status == ChannelStatus::FAILED) {
        return SwitchUrgency::IMMEDIATE;
    }
    
    // Immediate if critical faults detected
    auto fault_it = channel_fault_history_.find(channel_id);
    if (fault_it != channel_fault_history_.end()) {
        if (fault_it->second.critical_faults > 0) {
            return SwitchUrgency::IMMEDIATE;
        }
    }
    
    // High if health is very low
    if (info->health_percentage < 20.0) {
        return SwitchUrgency::HIGH;
    }
    
    // High if many consecutive faults
    if (fault_it != channel_fault_history_.end()) {
        if (fault_it->second.consecutive_faults >= criteria_.max_consecutive_faults) {
            return SwitchUrgency::HIGH;
        }
    }
    
    // Medium if health is below threshold
    if (info->health_percentage < criteria_.min_channel_health) {
        return SwitchUrgency::MEDIUM;
    }
    
    return SwitchUrgency::LOW;
}

const ChannelHealthInfo* AutomaticChannelSwitching::findChannelInfo(
    int channel_id,
    const std::vector<ChannelHealthInfo>& channel_info) const {
    const auto it = std::find_if(
        channel_info.begin(), channel_info.end(),
        [channel_id](const ChannelHealthInfo& info) {
            return info.channel_id == channel_id;
        });
    return it == channel_info.end() ? nullptr : &(*it);
}

} // namespace ap
