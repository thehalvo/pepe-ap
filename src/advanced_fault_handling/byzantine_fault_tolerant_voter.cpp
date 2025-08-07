#include "byzantine_fault_tolerant_voter.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <queue>
#include <random>

namespace ap {
namespace fault_handling {

template<typename T>
ByzantineFaultTolerantVoter<T>::ByzantineFaultTolerantVoter(const Configuration& config)
    : config_(config) {
    // Initialize channel states
    for (uint32_t i = 0; i < config_.total_channels; ++i) {
        channel_states_[i] = ChannelState::NORMAL;
        channel_deviation_counts_[i] = 0;
    }
}

template<typename T>
std::optional<ConsensusResult<T>> ByzantineFaultTolerantVoter<T>::reach_consensus(
    const std::vector<ChannelValue<T>>& channel_values) {
    
    auto start_time = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    metrics_.total_consensus_attempts++;
    
    // Filter out invalid or Byzantine channels
    auto valid_values = filter_valid_channels(channel_values);
    
    if (valid_values.size() < config_.min_channels_for_operation) {
        metrics_.failed_consensus++;
        return std::nullopt;
    }
    
    std::optional<ConsensusResult<T>> result;
    
    // Select consensus algorithm
    switch (config_.algorithm) {
        case ByzantineAlgorithm::SIMPLE_MAJORITY:
            result = simple_majority_voting(valid_values);
            break;
        case ByzantineAlgorithm::BYZANTINE_GENERALS:
            result = byzantine_generals_algorithm(valid_values);
            break;
        case ByzantineAlgorithm::PBFT:
            result = pbft_consensus(valid_values);
            break;
        case ByzantineAlgorithm::CASTRO_LISKOV:
            result = castro_liskov_consensus(valid_values);
            break;
        default:
            result = byzantine_generals_algorithm(valid_values);
    }
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    
    if (result) {
        metrics_.successful_consensus++;
        update_metrics(*result, duration);
        
        // Update channel health based on consensus
        for (const auto& value : channel_values) {
            bool is_deviating = std::find(result->byzantine_channels.begin(), 
                                        result->byzantine_channels.end(), 
                                        value.channel_id) != result->byzantine_channels.end();
            update_channel_health(value.channel_id, is_deviating);
        }
    } else {
        metrics_.failed_consensus++;
    }
    
    return result;
}

template<typename T>
std::optional<ConsensusResult<T>> ByzantineFaultTolerantVoter<T>::simple_majority_voting(
    const std::vector<ChannelValue<T>>& values) {
    
    // Count votes for each value
    std::unordered_map<T, std::vector<uint32_t>> vote_map;
    
    for (const auto& cv : values) {
        vote_map[cv.value].push_back(cv.channel_id);
    }
    
    // Find majority
    T majority_value;
    std::vector<uint32_t> majority_channels;
    size_t max_votes = 0;
    
    for (const auto& [value, channels] : vote_map) {
        if (channels.size() > max_votes) {
            max_votes = channels.size();
            majority_value = value;
            majority_channels = channels;
        }
    }
    
    // Check if we have absolute majority
    if (max_votes > values.size() / 2) {
        ConsensusResult<T> result;
        result.agreed_value = majority_value;
        result.agreeing_channels = majority_channels;
        result.consensus_round = 1;
        result.is_unanimous = (max_votes == values.size());
        result.confidence_factor = static_cast<float>(max_votes) / values.size();
        
        // Identify Byzantine channels
        for (const auto& cv : values) {
            if (std::find(majority_channels.begin(), majority_channels.end(), 
                         cv.channel_id) == majority_channels.end()) {
                result.byzantine_channels.push_back(cv.channel_id);
            }
        }
        
        return result;
    }
    
    return std::nullopt;
}

template<typename T>
std::optional<ConsensusResult<T>> ByzantineFaultTolerantVoter<T>::byzantine_generals_algorithm(
    const std::vector<ChannelValue<T>>& values) {
    
    const size_t n = values.size();
    const size_t max_byzantine = (n - 1) / 3;  // Byzantine fault tolerance: f < n/3
    
    if (n < 3 * max_byzantine + 1) {
        return std::nullopt;  // Not enough channels for Byzantine tolerance
    }
    
    // Phase 1: Exchange values (already done via channel_values)
    // Phase 2: Exchange what each channel heard from others
    std::vector<std::vector<std::optional<T>>> exchange_matrix(n, std::vector<std::optional<T>>(n));
    
    // Populate exchange matrix
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j) {
            if (i == j) {
                exchange_matrix[i][j] = values[i].value;
            } else {
                // In real implementation, this would involve message passing
                // For simulation, assume honest channels relay correctly
                if (channel_states_[values[i].channel_id] != ChannelState::CONFIRMED_BYZANTINE) {
                    exchange_matrix[i][j] = values[j].value;
                }
            }
        }
    }
    
    // Phase 3: Each channel computes majority for each position
    std::vector<T> decided_values;
    std::unordered_map<T, uint32_t> value_counts;
    
    for (size_t i = 0; i < n; ++i) {
        std::unordered_map<T, uint32_t> position_votes;
        
        for (size_t j = 0; j < n; ++j) {
            if (exchange_matrix[j][i].has_value()) {
                position_votes[exchange_matrix[j][i].value()]++;
            }
        }
        
        // Find majority for this position
        T position_majority;
        uint32_t max_votes = 0;
        
        for (const auto& [value, count] : position_votes) {
            if (count > max_votes) {
                max_votes = count;
                position_majority = value;
            }
        }
        
        if (max_votes > n / 2) {
            decided_values.push_back(position_majority);
            value_counts[position_majority]++;
        }
    }
    
    // Final decision: majority of decided values
    T final_value;
    uint32_t max_count = 0;
    
    for (const auto& [value, count] : value_counts) {
        if (count > max_count) {
            max_count = count;
            final_value = value;
        }
    }
    
    if (max_count > n - max_byzantine) {
        ConsensusResult<T> result;
        result.agreed_value = final_value;
        result.consensus_round = 3;  // Byzantine Generals uses 3 rounds
        result.is_unanimous = (max_count == n);
        result.confidence_factor = static_cast<float>(max_count) / n;
        
        // Identify agreeing and Byzantine channels
        for (const auto& cv : values) {
            if (cv.value == final_value) {
                result.agreeing_channels.push_back(cv.channel_id);
            } else {
                result.byzantine_channels.push_back(cv.channel_id);
            }
        }
        
        return result;
    }
    
    return std::nullopt;
}

template<typename T>
std::optional<ConsensusResult<T>> ByzantineFaultTolerantVoter<T>::pbft_consensus(
    const std::vector<ChannelValue<T>>& values) {
    
    const size_t n = values.size();
    const size_t f = (n - 1) / 3;  // Maximum Byzantine faults
    
    if (n < 3 * f + 1) {
        return std::nullopt;
    }
    
    // PBFT Phase 1: Pre-prepare
    // Primary (view leader) proposes a value
    uint32_t primary_id = current_view_ % n;
    T proposed_value;
    
    auto primary_it = std::find_if(values.begin(), values.end(),
        [primary_id](const ChannelValue<T>& cv) { 
            return cv.channel_id == primary_id; 
        });
    
    if (primary_it != values.end() && 
        channel_states_[primary_id] != ChannelState::CONFIRMED_BYZANTINE) {
        proposed_value = primary_it->value;
    } else {
        // Primary is Byzantine or missing, trigger view change
        current_view_++;
        return pbft_consensus(values);  // Retry with new primary
    }
    
    // Broadcast pre-prepare
    broadcast_preprepare(proposed_value);
    
    // PBFT Phase 2: Prepare
    // Each backup validates and broadcasts prepare
    uint32_t prepare_count = 1;  // Primary counts as one
    
    for (const auto& cv : values) {
        if (cv.channel_id != primary_id && cv.value == proposed_value) {
            prepare_count++;
        }
    }
    
    if (prepare_count < 2 * f + 1) {
        // Not enough prepares, consensus failed
        return std::nullopt;
    }
    
    // Broadcast prepare messages
    Message prepare_msg;
    prepare_msg.type = Message::PREPARE;
    prepare_msg.value = proposed_value;
    prepare_msg.view_number = current_view_;
    prepare_msg.sequence_number = sequence_counter_;
    broadcast_prepare(prepare_msg);
    
    // PBFT Phase 3: Commit
    // After receiving 2f+1 prepares, broadcast commit
    broadcast_commit(proposed_value);
    
    // Wait for 2f+1 commits
    uint32_t commit_count = count_matching_messages(Message::COMMIT, proposed_value);
    
    if (commit_count >= 2 * f + 1) {
        ConsensusResult<T> result;
        result.agreed_value = proposed_value;
        result.consensus_round = 3;  // PBFT uses 3 phases
        result.is_unanimous = (commit_count == n);
        result.confidence_factor = static_cast<float>(commit_count) / n;
        
        // Identify channels
        for (const auto& cv : values) {
            if (cv.value == proposed_value) {
                result.agreeing_channels.push_back(cv.channel_id);
            } else {
                result.byzantine_channels.push_back(cv.channel_id);
                metrics_.byzantine_detections++;
            }
        }
        
        sequence_counter_++;
        return result;
    }
    
    return std::nullopt;
}

template<typename T>
std::optional<ConsensusResult<T>> ByzantineFaultTolerantVoter<T>::castro_liskov_consensus(
    const std::vector<ChannelValue<T>>& values) {
    // Castro-Liskov is an optimized version of PBFT
    // Main optimizations:
    // 1. Batching of requests
    // 2. Optimistic fast path when all nodes agree
    // 3. Cryptographic optimizations
    
    const size_t n = values.size();
    const size_t f = (n - 1) / 3;
    
    // Fast path: Check if all non-Byzantine nodes agree
    std::unordered_map<T, uint32_t> value_counts;
    for (const auto& cv : values) {
        if (channel_states_[cv.channel_id] != ChannelState::CONFIRMED_BYZANTINE) {
            value_counts[cv.value]++;
        }
    }
    
    // If all honest nodes agree, use fast path
    for (const auto& [value, count] : value_counts) {
        if (count == n - f) {  // All honest nodes agree
            ConsensusResult<T> result;
            result.agreed_value = value;
            result.consensus_round = 1;  // Fast path
            result.is_unanimous = (count == n);
            result.confidence_factor = 1.0f;  // High confidence in fast path
            
            for (const auto& cv : values) {
                if (cv.value == value) {
                    result.agreeing_channels.push_back(cv.channel_id);
                } else {
                    result.byzantine_channels.push_back(cv.channel_id);
                }
            }
            
            return result;
        }
    }
    
    // Fall back to standard PBFT
    return pbft_consensus(values);
}

template<typename T>
void ByzantineFaultTolerantVoter<T>::mark_channel_byzantine(uint32_t channel_id) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    channel_states_[channel_id] = ChannelState::CONFIRMED_BYZANTINE;
    byzantine_detection_times_[channel_id] = std::chrono::steady_clock::now();
}

template<typename T>
void ByzantineFaultTolerantVoter<T>::recover_channel(uint32_t channel_id) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    if (!config_.enable_channel_recovery) {
        return;
    }
    
    auto it = byzantine_detection_times_.find(channel_id);
    if (it != byzantine_detection_times_.end()) {
        auto time_since_detection = std::chrono::steady_clock::now() - it->second;
        if (time_since_detection >= config_.recovery_cool_down) {
            channel_states_[channel_id] = ChannelState::RECOVERING;
            channel_deviation_counts_[channel_id] = 0;
            
            // After successful recovery period, mark as normal
            // In real implementation, this would involve validation tests
            channel_states_[channel_id] = ChannelState::NORMAL;
            byzantine_detection_times_.erase(it);
        }
    }
}

template<typename T>
ChannelState ByzantineFaultTolerantVoter<T>::get_channel_state(uint32_t channel_id) const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto it = channel_states_.find(channel_id);
    return (it != channel_states_.end()) ? it->second : ChannelState::NORMAL;
}

template<typename T>
std::vector<uint32_t> ByzantineFaultTolerantVoter<T>::get_byzantine_channels() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    std::vector<uint32_t> byzantine_channels;
    
    for (const auto& [channel_id, state] : channel_states_) {
        if (state == ChannelState::CONFIRMED_BYZANTINE || 
            state == ChannelState::SUSPECTED_BYZANTINE) {
            byzantine_channels.push_back(channel_id);
        }
    }
    
    return byzantine_channels;
}

template<typename T>
bool ByzantineFaultTolerantVoter<T>::validate_channel_value(const ChannelValue<T>& value) const {
    // Check timestamp freshness
    auto age = std::chrono::steady_clock::now() - value.timestamp;
    if (age > config_.message_timeout) {
        return false;
    }
    
    // Check channel state
    auto it = channel_states_.find(value.channel_id);
    if (it != channel_states_.end() && it->second == ChannelState::ISOLATED) {
        return false;
    }
    
    // Verify authentication if enabled
    if (config_.enable_authentication && !value.is_authenticated) {
        return false;
    }
    
    return true;
}

template<typename T>
bool ByzantineFaultTolerantVoter<T>::is_byzantine_behavior(
    const T& value, const std::vector<T>& all_values) const {
    
    // Calculate median or mode of all values
    std::vector<T> sorted_values = all_values;
    std::sort(sorted_values.begin(), sorted_values.end());
    
    T median_value = sorted_values[sorted_values.size() / 2];
    
    // Check if value deviates significantly from median
    // This is a simplified check - real implementation would be type-specific
    // For numeric types, could use percentage deviation
    // For discrete types, could use exact matching
    
    return false;  // Placeholder - needs type-specific implementation
}

template<typename T>
std::vector<ChannelValue<T>> ByzantineFaultTolerantVoter<T>::filter_valid_channels(
    const std::vector<ChannelValue<T>>& values) const {
    
    std::vector<ChannelValue<T>> valid_values;
    
    for (const auto& cv : values) {
        if (validate_channel_value(cv)) {
            valid_values.push_back(cv);
        }
    }
    
    return valid_values;
}

template<typename T>
void ByzantineFaultTolerantVoter<T>::update_channel_health(
    uint32_t channel_id, bool is_deviating) {
    
    if (is_deviating) {
        channel_deviation_counts_[channel_id]++;
        
        // Threshold for Byzantine detection
        const uint32_t DEVIATION_THRESHOLD = 5;
        
        if (channel_deviation_counts_[channel_id] >= DEVIATION_THRESHOLD) {
            if (channel_states_[channel_id] == ChannelState::NORMAL) {
                channel_states_[channel_id] = ChannelState::SUSPECTED_BYZANTINE;
            } else if (channel_states_[channel_id] == ChannelState::SUSPECTED_BYZANTINE) {
                channel_states_[channel_id] = ChannelState::CONFIRMED_BYZANTINE;
                byzantine_detection_times_[channel_id] = std::chrono::steady_clock::now();
            }
        }
    } else {
        // Slowly recover reputation
        if (channel_deviation_counts_[channel_id] > 0) {
            channel_deviation_counts_[channel_id]--;
        }
    }
}

template<typename T>
void ByzantineFaultTolerantVoter<T>::update_metrics(
    const ConsensusResult<T>& result, std::chrono::microseconds duration) {
    
    result.consensus_duration = duration;
    
    // Update average consensus time
    uint64_t total_time = metrics_.average_consensus_time.count() * 
                         (metrics_.successful_consensus - 1) + duration.count();
    metrics_.average_consensus_time = std::chrono::microseconds(
        total_time / metrics_.successful_consensus);
    
    // Update worst case time
    if (duration > metrics_.worst_consensus_time) {
        metrics_.worst_consensus_time = duration;
    }
    
    // Update success rate
    metrics_.consensus_success_rate = static_cast<float>(metrics_.successful_consensus) / 
                                     metrics_.total_consensus_attempts;
}

template<typename T>
void ByzantineFaultTolerantVoter<T>::broadcast_preprepare(const T& value) {
    Message msg;
    msg.type = Message::PREPREPARE;
    msg.value = value;
    msg.view_number = current_view_;
    msg.sequence_number = sequence_counter_;
    msg.sender_id = current_view_ % config_.total_channels;  // Primary
    
    message_log_.push_back(msg);
}

template<typename T>
void ByzantineFaultTolerantVoter<T>::broadcast_prepare(const Message& preprepare) {
    Message msg;
    msg.type = Message::PREPARE;
    msg.value = preprepare.value;
    msg.view_number = preprepare.view_number;
    msg.sequence_number = preprepare.sequence_number;
    
    // Each non-primary node broadcasts
    for (uint32_t i = 0; i < config_.total_channels; ++i) {
        if (i != preprepare.sender_id) {
            msg.sender_id = i;
            message_log_.push_back(msg);
        }
    }
}

template<typename T>
void ByzantineFaultTolerantVoter<T>::broadcast_commit(const T& value) {
    Message msg;
    msg.type = Message::COMMIT;
    msg.value = value;
    msg.view_number = current_view_;
    msg.sequence_number = sequence_counter_;
    
    // All nodes broadcast commit
    for (uint32_t i = 0; i < config_.total_channels; ++i) {
        msg.sender_id = i;
        message_log_.push_back(msg);
    }
}

template<typename T>
uint32_t ByzantineFaultTolerantVoter<T>::count_matching_messages(
    Message::Type type, const T& value) const {
    
    uint32_t count = 0;
    
    for (const auto& msg : message_log_) {
        if (msg.type == type && 
            msg.value == value && 
            msg.view_number == current_view_ &&
            msg.sequence_number == sequence_counter_) {
            count++;
        }
    }
    
    return count;
}

// FlightControlByzantineVoter implementation
bool FlightControlByzantineVoter::FlightControlData::operator==(
    const FlightControlData& other) const {
    
    return std::abs(pitch_command - other.pitch_command) < COMMAND_TOLERANCE &&
           std::abs(roll_command - other.roll_command) < COMMAND_TOLERANCE &&
           std::abs(yaw_command - other.yaw_command) < COMMAND_TOLERANCE &&
           std::abs(throttle_command - other.throttle_command) < COMMAND_TOLERANCE &&
           mode_command == other.mode_command &&
           autopilot_engaged == other.autopilot_engaged;
}

FlightControlByzantineVoter::FlightConsensusResult 
FlightControlByzantineVoter::reach_flight_consensus(
    const std::vector<ChannelValue<FlightControlData>>& channel_values) {
    
    // Use Byzantine fault tolerant voting for flight control
    ByzantineFaultTolerantVoter<FlightControlData>::Configuration config;
    config.total_channels = channel_values.size();
    config.min_channels_for_operation = 2;
    config.algorithm = ByzantineAlgorithm::CASTRO_LISKOV;  // Fast path for critical control
    config.consensus_timeout = std::chrono::milliseconds(20);  // Tight deadline for flight control
    
    ByzantineFaultTolerantVoter<FlightControlData> voter(config);
    
    auto consensus = voter.reach_consensus(channel_values);
    
    FlightConsensusResult result;
    
    if (consensus) {
        result.agreed_commands = consensus->agreed_value;
        result.agreeing_channels = consensus->agreeing_channels;
        result.byzantine_channels = consensus->byzantine_channels;
        
        // Safety check on agreed commands
        if (!is_command_safe(result.agreed_commands)) {
            result.safety_override_triggered = true;
            result.safety_reason = "Commands exceed safe operating limits";
            
            // Apply safety limits
            result.agreed_commands.pitch_command = std::clamp(
                result.agreed_commands.pitch_command, -30.0f, 30.0f);
            result.agreed_commands.roll_command = std::clamp(
                result.agreed_commands.roll_command, -60.0f, 60.0f);
            result.agreed_commands.throttle_command = std::clamp(
                result.agreed_commands.throttle_command, 0.0f, 1.0f);
        }
    } else {
        // No consensus - use safe defaults
        result.safety_override_triggered = true;
        result.safety_reason = "Byzantine consensus failed - using safe defaults";
        result.agreed_commands = {0.0f, 0.0f, 0.0f, 0.3f, 0, false};  // Level flight, 30% throttle
    }
    
    return result;
}

bool FlightControlByzantineVoter::are_commands_equivalent(
    const FlightControlData& a, const FlightControlData& b) const {
    
    return a == b;  // Uses operator== with tolerance
}

bool FlightControlByzantineVoter::is_command_safe(const FlightControlData& cmd) const {
    // Check command limits
    if (std::abs(cmd.pitch_command) > 35.0f ||
        std::abs(cmd.roll_command) > 65.0f ||
        cmd.throttle_command < 0.0f || cmd.throttle_command > 1.0f) {
        return false;
    }
    
    // Check for unrealistic command combinations
    if (cmd.autopilot_engaged && 
        (std::abs(cmd.pitch_command) > 25.0f || std::abs(cmd.roll_command) > 45.0f)) {
        return false;  // Autopilot shouldn't command extreme attitudes
    }
    
    return true;
}

// Explicit template instantiations
template class ByzantineFaultTolerantVoter<float>;
template class ByzantineFaultTolerantVoter<double>;
template class ByzantineFaultTolerantVoter<int>;
template class ByzantineFaultTolerantVoter<uint32_t>;
template class ByzantineFaultTolerantVoter<bool>;
template class ByzantineFaultTolerantVoter<FlightControlByzantineVoter::FlightControlData>;

}  // namespace fault_handling
}  // namespace ap