#include "redundancy_manager.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace ap {

RedundancyManager::RedundancyManager()
    : active_channel_id_(0),
      last_switch_time_(std::chrono::steady_clock::now()),
      num_channels_(0),
      normal_operation_(true) {
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Redundancy Manager created");
}

StatusCode RedundancyManager::initialize(int num_channels) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "Initializing Redundancy Manager with " + 
               std::to_string(num_channels) + " channels");
    
    // Ensure the requested number of channels is valid (at least 2 for redundancy)
    if (num_channels < 2) {
        AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_CONFIGURATION_ERROR,
                    "Insufficient number of channels for redundancy: " + 
                    std::to_string(num_channels));
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    num_channels_ = num_channels;
    channels_.clear();
    
    // Create the channels
    for (int i = 0; i < num_channels; i++) {
        try {
            auto channel = std::make_unique<FCCChannel>(i);
            StatusCode status = channel->initialize();
            
            if (status != StatusCode::OK) {
                AP_FCC_ERROR(FCCErrors::CHANNEL_INITIALIZATION_FAILED,
                            "Failed to initialize channel " + std::to_string(i));
                return status;
            }
            
            channels_.push_back(std::move(channel));
        } catch (const std::exception& e) {
            AP_FCC_ERROR(FCCErrors::CHANNEL_INITIALIZATION_FAILED,
                        "Exception while creating channel " + std::to_string(i) + 
                        ": " + e.what());
            return StatusCode::ERROR_GENERAL;
        }
    }
    
    // Set initial active channel
    active_channel_id_ = 0;
    
    // Set to normal operation
    normal_operation_ = true;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "Redundancy Manager initialized successfully with " + 
               std::to_string(num_channels) + " channels");
    return StatusCode::OK;
}

ControlCommands RedundancyManager::process(const SensorData& sensor_data, AutopilotMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL, 
                "Redundancy Manager processing sensor data across all channels");
    
    // Check if we have channels
    if (channels_.empty()) {
        AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_NOT_INITIALIZED,
                    "No channels available for processing");
        return ControlCommands{};
    }
    
    // Process in all channels and collect results
    std::vector<ControlCommands> channel_commands;
    std::vector<int> active_channels;
    
    for (size_t i = 0; i < channels_.size(); i++) {
        auto& channel = channels_[i];
        
        // Check if channel is available for processing
        if (channel->getStatus() == ChannelStatus::ACTIVE || 
            channel->getStatus() == ChannelStatus::DEGRADED) {
            
            // Process the sensor data
            ControlCommands commands = channel->process(sensor_data, mode);
            channel_commands.push_back(commands);
            active_channels.push_back(i);
            
            AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                        "Channel " + std::to_string(i) + " processed data");
        } else {
            AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                        "Channel " + std::to_string(i) + " skipped (status: " + 
                        channelStatusToString(channel->getStatus()) + ")");
        }
    }
    
    // Check if we have any commands from active channels
    if (channel_commands.empty()) {
        AP_FCC_CRITICAL(FCCErrors::NO_ACTIVE_CHANNELS_REMAINING,
                       "No active channels remaining, cannot process sensor data");
        normal_operation_ = false;
        return ControlCommands{};
    }
    
    // Detect channel failures based on command comparison
    detectChannelFailures(channel_commands, active_channels);
    
    // Select the best control commands using voting
    ControlCommands selected_commands = voteOnCommands(channel_commands, active_channels);
    
    // Update normal operation flag
    updateNormalOperationStatus();
    
    return selected_commands;
}

ChannelStatus RedundancyManager::getChannelStatus(int channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (channel_id < 0 || channel_id >= static_cast<int>(channels_.size())) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_ID_OUT_OF_RANGE,
                    "Channel ID out of range: " + std::to_string(channel_id));
        return ChannelStatus::FAILED;
    }
    
    return channels_[channel_id]->getStatus();
}

bool RedundancyManager::isNormal() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return normal_operation_;
}

int RedundancyManager::getActiveChannelCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    int count = 0;
    for (const auto& channel : channels_) {
        if (channel->getStatus() == ChannelStatus::ACTIVE) {
            count++;
        }
    }
    
    return count;
}

bool RedundancyManager::crossCheckCommands(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {
    
    // We need at least 2 channels to cross-check
    if (commands.size() < 2) {
        return true;  // Only one command, no cross-check possible
    }
    
    // Define threshold for acceptable difference between commands
    const double elevator_threshold = 0.1;
    const double aileron_threshold = 0.1;
    const double rudder_threshold = 0.1;
    const double throttle_threshold = 0.1;
    
    bool all_match = true;
    
    // Compare each channel with every other channel
    for (size_t i = 0; i < commands.size(); i++) {
        for (size_t j = i + 1; j < commands.size(); j++) {
            const auto& cmd1 = commands[i];
            const auto& cmd2 = commands[j];
            
            // Check if commands are within acceptable thresholds
            bool elevator_match = std::abs(cmd1.elevator - cmd2.elevator) <= elevator_threshold;
            bool aileron_match = std::abs(cmd1.aileron - cmd2.aileron) <= aileron_threshold;
            bool rudder_match = std::abs(cmd1.rudder - cmd2.rudder) <= rudder_threshold;
            bool throttle_match = std::abs(cmd1.throttle - cmd2.throttle) <= throttle_threshold;
            
            if (!elevator_match || !aileron_match || !rudder_match || !throttle_match) {
                all_match = false;
                
                AP_FCC_WARNING(FCCErrors::CHANNEL_CROSS_CHECK_FAILED,
                             "Cross-check failed between channels " + 
                             std::to_string(active_channels[i]) + " and " + 
                             std::to_string(active_channels[j]));
                
                // Log details about the failed cross-check
                if (!elevator_match) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                                  "Elevator mismatch: " + 
                                  std::to_string(cmd1.elevator) + " vs " + 
                                  std::to_string(cmd2.elevator));
                }
                if (!aileron_match) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                                  "Aileron mismatch: " + 
                                  std::to_string(cmd1.aileron) + " vs " + 
                                  std::to_string(cmd2.aileron));
                }
                if (!rudder_match) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                                  "Rudder mismatch: " + 
                                  std::to_string(cmd1.rudder) + " vs " + 
                                  std::to_string(cmd2.rudder));
                }
                if (!throttle_match) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                                  "Throttle mismatch: " + 
                                  std::to_string(cmd1.throttle) + " vs " + 
                                  std::to_string(cmd2.throttle));
                }
            }
        }
    }
    
    return all_match;
}

ControlCommands RedundancyManager::voteOnCommands(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {
    
    // If only one channel is available, use its commands
    if (commands.size() == 1) {
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                    "Only one active channel, using commands from channel " + 
                    std::to_string(active_channels[0]));
        return commands[0];
    }
    
    // Triple Redundant System: Use middle-value selection
    if (commands.size() >= 3) {
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                    "Using middle-value selection for commands from " + 
                    std::to_string(commands.size()) + " channels");
        
        ControlCommands selected;
        
        // Sort values for each control and select the middle one (median)
        std::vector<double> elevator_values;
        std::vector<double> aileron_values;
        std::vector<double> rudder_values;
        std::vector<double> throttle_values;
        
        for (const auto& cmd : commands) {
            elevator_values.push_back(cmd.elevator);
            aileron_values.push_back(cmd.aileron);
            rudder_values.push_back(cmd.rudder);
            throttle_values.push_back(cmd.throttle);
        }
        
        std::sort(elevator_values.begin(), elevator_values.end());
        std::sort(aileron_values.begin(), aileron_values.end());
        std::sort(rudder_values.begin(), rudder_values.end());
        std::sort(throttle_values.begin(), throttle_values.end());
        
        // Select the median value
        size_t middle_index = elevator_values.size() / 2;
        selected.elevator = elevator_values[middle_index];
        selected.aileron = aileron_values[middle_index];
        selected.rudder = rudder_values[middle_index];
        selected.throttle = throttle_values[middle_index];
        
        return selected;
    }
    
    // Dual Redundant System: If commands match within thresholds, average them
    // If they don't match, use the command from the healthiest channel
    bool cross_check_passed = crossCheckCommands(commands, active_channels);
    
    if (cross_check_passed) {
        // Commands match, average them
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                    "Commands match within thresholds, averaging");
        
        ControlCommands averaged;
        
        // Calculate average for each control
        double elevator_sum = 0.0, aileron_sum = 0.0, rudder_sum = 0.0, throttle_sum = 0.0;
        
        for (const auto& cmd : commands) {
            elevator_sum += cmd.elevator;
            aileron_sum += cmd.aileron;
            rudder_sum += cmd.rudder;
            throttle_sum += cmd.throttle;
        }
        
        averaged.elevator = elevator_sum / commands.size();
        averaged.aileron = aileron_sum / commands.size();
        averaged.rudder = rudder_sum / commands.size();
        averaged.throttle = throttle_sum / commands.size();
        
        return averaged;
    } else {
        // Commands don't match, find the healthiest channel
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Commands do not match, selecting healthiest channel");
        
        int healthiest_channel_index = 0;
        double highest_health = -1.0;
        
        for (size_t i = 0; i < active_channels.size(); i++) {
            double health = channels_[active_channels[i]]->getHealth();
            if (health > highest_health) {
                highest_health = health;
                healthiest_channel_index = i;
            }
        }
        
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Selected channel " + std::to_string(active_channels[healthiest_channel_index]) + 
                      " with health " + std::to_string(highest_health) + "%");
        
        return commands[healthiest_channel_index];
    }
}

void RedundancyManager::detectChannelFailures(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {
    
    // We need at least 2 channels to detect failures
    if (commands.size() < 2) {
        return;
    }
    
    // Define threshold for acceptable difference between commands
    const double elevator_threshold = 0.2;
    const double aileron_threshold = 0.2;
    const double rudder_threshold = 0.2;
    const double throttle_threshold = 0.2;
    
    // Count how many matches each channel has with other channels
    std::vector<int> match_count(active_channels.size(), 0);
    
    // Compare each channel with every other channel
    for (size_t i = 0; i < commands.size(); i++) {
        for (size_t j = 0; j < commands.size(); j++) {
            if (i == j) continue;
            
            const auto& cmd1 = commands[i];
            const auto& cmd2 = commands[j];
            
            // Check if commands are within acceptable thresholds
            bool elevator_match = std::abs(cmd1.elevator - cmd2.elevator) <= elevator_threshold;
            bool aileron_match = std::abs(cmd1.aileron - cmd2.aileron) <= aileron_threshold;
            bool rudder_match = std::abs(cmd1.rudder - cmd2.rudder) <= rudder_threshold;
            bool throttle_match = std::abs(cmd1.throttle - cmd2.throttle) <= throttle_threshold;
            
            // If all controls match, increment the match count
            if (elevator_match && aileron_match && rudder_match && throttle_match) {
                match_count[i]++;
            }
        }
    }
    
    // Check if any channel has significantly fewer matches than others
    // which would indicate it's producing outlier values
    for (size_t i = 0; i < match_count.size(); i++) {
        // In a triplex system, a healthy channel should match with at least one other channel
        if (match_count[i] == 0 && commands.size() >= 3) {
            int channel_id = active_channels[i];
            
            AP_FCC_ERROR(FCCErrors::CHANNEL_PRODUCING_OUTLIER_VALUES,
                       "Channel " + std::to_string(channel_id) + 
                       " is producing outlier values, degrading health");
            
            // Degrade the health of this channel
            channels_[channel_id]->degradeHealth(30.0);
            
            // If channel health drops too low, it will automatically become DEGRADED or FAILED
            // through the channel's own health management
        }
    }
}

void RedundancyManager::updateNormalOperationStatus() {
    int active_count = 0;
    int degraded_count = 0;
    int failed_count = 0;
    
    for (const auto& channel : channels_) {
        switch (channel->getStatus()) {
            case ChannelStatus::ACTIVE:
                active_count++;
                break;
            case ChannelStatus::DEGRADED:
                degraded_count++;
                break;
            case ChannelStatus::FAILED:
                failed_count++;
                break;
            default:
                break;
        }
    }
    
    // For a triplex system:
    // - Normal: All 3 channels active
    // - Degraded but acceptable: 2 active, 1 degraded or failed
    // - Critical: 2 or more channels failed, or only 1 active channel
    
    if (num_channels_ == 3) {
        if (active_count == 3) {
            normal_operation_ = true;
            AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                        "Redundancy status: NORMAL (3 active channels)");
        }
        else if (active_count == 2) {
            normal_operation_ = true;  // Still considered normal with 2 active channels
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Redundancy status: DEGRADED (2 active channels)");
        }
        else if (active_count == 1) {
            normal_operation_ = false;
            AP_FCC_ERROR(FCCErrors::REDUNDANCY_REDUCED_TO_SINGLE_CHANNEL,
                       "Redundancy status: CRITICAL (only 1 active channel)");
        }
        else {
            normal_operation_ = false;
            AP_FCC_CRITICAL(FCCErrors::NO_ACTIVE_CHANNELS_REMAINING,
                          "Redundancy status: FAILED (no active channels)");
        }
    }
    // For a duplex system:
    // - Normal: Both channels active
    // - Degraded: 1 active, 1 degraded or failed
    // - Critical: No active channels
    else if (num_channels_ == 2) {
        if (active_count == 2) {
            normal_operation_ = true;
            AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                        "Redundancy status: NORMAL (2 active channels)");
        }
        else if (active_count == 1) {
            normal_operation_ = false;  // In duplex, we're in a critical state with only 1 channel
            AP_FCC_ERROR(FCCErrors::REDUNDANCY_REDUCED_TO_SINGLE_CHANNEL,
                       "Redundancy status: CRITICAL (only 1 active channel)");
        }
        else {
            normal_operation_ = false;
            AP_FCC_CRITICAL(FCCErrors::NO_ACTIVE_CHANNELS_REMAINING,
                          "Redundancy status: FAILED (no active channels)");
        }
    }
}

std::string RedundancyManager::channelStatusToString(ChannelStatus status) const {
    switch (status) {
        case ChannelStatus::ACTIVE:
            return "ACTIVE";
        case ChannelStatus::STANDBY:
            return "STANDBY";
        case ChannelStatus::FAILED:
            return "FAILED";
        case ChannelStatus::DEGRADED:
            return "DEGRADED";
        default:
            return "UNKNOWN";
    }
}

} // namespace ap