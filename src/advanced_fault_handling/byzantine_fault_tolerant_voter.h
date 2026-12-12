#pragma once

#include <string>
#include <vector>
#include <unordered_map>
#include <memory>
#include <functional>
#include <chrono>
#include <optional>
#include <algorithm>
#include <set>
#include <mutex>

namespace ap {
namespace fault_handling {

template<typename T>
struct ChannelValue {
    uint32_t channel_id;
    T value;
    std::chrono::steady_clock::time_point timestamp;
    bool is_authenticated;
    std::vector<uint8_t> signature;
    
    bool operator==(const ChannelValue& other) const {
        return channel_id == other.channel_id && value == other.value;
    }
};

template<typename T>
struct ConsensusResult {
    T agreed_value;
    std::vector<uint32_t> agreeing_channels;
    std::vector<uint32_t> byzantine_channels;
    uint32_t consensus_round;
    std::chrono::microseconds consensus_duration;
    bool is_unanimous;
    float confidence_factor;  // 0.0 to 1.0
};

enum class ByzantineAlgorithm {
    SIMPLE_MAJORITY,      // Basic majority voting (tolerates < n/2 faults)
    BYZANTINE_GENERALS,   // Classic Byzantine Generals (tolerates < n/3 faults)
    PBFT,                // Practical Byzantine Fault Tolerance
    CASTRO_LISKOV,       // Castro-Liskov variant of PBFT
    FLP_CONSENSUS,       // FLP-based consensus with randomization
    HEX_BYZANTINE        // Hexagonal Byzantine agreement
};

enum class ChannelState {
    NORMAL,
    SUSPECTED_BYZANTINE,
    CONFIRMED_BYZANTINE,
    ISOLATED,
    RECOVERING
};

template<typename T>
class ByzantineFaultTolerantVoter {
public:
    struct Configuration {
        uint32_t total_channels{3};
        uint32_t min_channels_for_operation{2};
        ByzantineAlgorithm algorithm{ByzantineAlgorithm::BYZANTINE_GENERALS};
        std::chrono::milliseconds consensus_timeout{100};
        std::chrono::milliseconds message_timeout{20};
        uint32_t max_consensus_rounds{5};
        bool enable_authentication{true};
        bool enable_channel_recovery{true};
        std::chrono::seconds recovery_cool_down{60};
        float byzantine_detection_threshold{0.3f};  // Channels deviating > 30% considered Byzantine
    };

    explicit ByzantineFaultTolerantVoter(const Configuration& config);
    ~ByzantineFaultTolerantVoter() = default;

    // Main consensus interface
    std::optional<ConsensusResult<T>> reach_consensus(
        const std::vector<ChannelValue<T>>& channel_values);

    // Channel management
    void mark_channel_byzantine(uint32_t channel_id);
    void recover_channel(uint32_t channel_id);
    ChannelState get_channel_state(uint32_t channel_id) const;
    std::vector<uint32_t> get_byzantine_channels() const;
    
    // Configuration and monitoring
    void update_configuration(const Configuration& new_config);
    Configuration get_configuration() const;
    
    // Performance metrics
    struct PerformanceMetrics {
        uint64_t total_consensus_attempts{0};
        uint64_t successful_consensus{0};
        uint64_t failed_consensus{0};
        uint64_t byzantine_detections{0};
        std::chrono::microseconds average_consensus_time{0};
        std::chrono::microseconds worst_consensus_time{0};
        float consensus_success_rate{0.0f};
    };
    
    PerformanceMetrics get_performance_metrics() const;
    void reset_performance_metrics();

private:
    Configuration config_;
    mutable std::mutex state_mutex_;
    
    // Channel state tracking
    std::unordered_map<uint32_t, ChannelState> channel_states_;
    std::unordered_map<uint32_t, std::chrono::steady_clock::time_point> byzantine_detection_times_;
    std::unordered_map<uint32_t, uint32_t> channel_deviation_counts_;
    
    // Performance tracking
    PerformanceMetrics metrics_;
    
    // Algorithm implementations
    std::optional<ConsensusResult<T>> simple_majority_voting(
        const std::vector<ChannelValue<T>>& values);
    
    std::optional<ConsensusResult<T>> byzantine_generals_algorithm(
        const std::vector<ChannelValue<T>>& values);
    
    std::optional<ConsensusResult<T>> pbft_consensus(
        const std::vector<ChannelValue<T>>& values);
    
    std::optional<ConsensusResult<T>> castro_liskov_consensus(
        const std::vector<ChannelValue<T>>& values);
    
    // Helper functions
    bool validate_channel_value(const ChannelValue<T>& value) const;
    bool is_byzantine_behavior(const T& value, const std::vector<T>& all_values) const;
    std::vector<ChannelValue<T>> filter_valid_channels(
        const std::vector<ChannelValue<T>>& values) const;
    void update_channel_health(uint32_t channel_id, bool is_deviating);
    void update_metrics(ConsensusResult<T>& result,
                       std::chrono::microseconds duration);
    
    // Message passing for PBFT
    struct Message {
        enum Type { PREPREPARE, PREPARE, COMMIT };
        Type type;
        uint32_t view_number;
        uint32_t sequence_number;
        T value;
        uint32_t sender_id;
        std::vector<uint8_t> signature;
    };
    
    std::vector<Message> message_log_;
    uint32_t current_view_{0};
    uint32_t sequence_counter_{0};
    
    // PBFT helper functions
    void broadcast_preprepare(const T& value);
    void broadcast_prepare(const Message& preprepare);
    void broadcast_commit(const T& value);
    bool verify_message_signature(const Message& msg) const;
    uint32_t count_matching_messages(Message::Type type, const T& value) const;
};

// Template class for multi-value Byzantine consensus
template<typename T>
class MultiValueByzantineVoter {
public:
    struct MultiConsensusResult {
        std::unordered_map<std::string, T> agreed_values;  // field_name -> value
        std::unordered_map<std::string, std::vector<uint32_t>> byzantine_fields;
        bool full_consensus_achieved;
        float overall_confidence;
    };
    
    MultiConsensusResult reach_multi_consensus(
        const std::unordered_map<std::string, std::vector<ChannelValue<T>>>& field_values);
    
private:
    std::unordered_map<std::string, std::unique_ptr<ByzantineFaultTolerantVoter<T>>> field_voters_;
};

// Specialized voter for flight control data
class FlightControlByzantineVoter {
public:
    struct FlightControlData {
        float pitch_command;
        float roll_command;
        float yaw_command;
        float throttle_command;
        uint32_t mode_command;
        bool autopilot_engaged;

        bool operator==(const FlightControlData& other) const;
        bool operator<(const FlightControlData& other) const {
            if (pitch_command != other.pitch_command) return pitch_command < other.pitch_command;
            if (roll_command != other.roll_command) return roll_command < other.roll_command;
            if (yaw_command != other.yaw_command) return yaw_command < other.yaw_command;
            if (throttle_command != other.throttle_command) return throttle_command < other.throttle_command;
            if (mode_command != other.mode_command) return mode_command < other.mode_command;
            return autopilot_engaged < other.autopilot_engaged;
        }
    };
    
    struct FlightConsensusResult {
        FlightControlData agreed_commands;
        std::vector<uint32_t> agreeing_channels;
        std::vector<uint32_t> byzantine_channels;
        bool safety_override_triggered;
        std::string safety_reason;
    };
    
    FlightConsensusResult reach_flight_consensus(
        const std::vector<ChannelValue<FlightControlData>>& channel_values);
    
private:
    static constexpr float COMMAND_TOLERANCE = 0.05f;  // 5% tolerance for analog values
    static constexpr uint32_t MODE_AGREEMENT_THRESHOLD = 2;  // At least 2 channels must agree on mode
    
    bool are_commands_equivalent(const FlightControlData& a, const FlightControlData& b) const;
    bool is_command_safe(const FlightControlData& cmd) const;
};

}  // namespace fault_handling
}  // namespace ap

namespace std {
template<>
struct hash<ap::fault_handling::FlightControlByzantineVoter::FlightControlData> {
    size_t operator()(const ap::fault_handling::FlightControlByzantineVoter::FlightControlData& data) const {
        size_t h1 = std::hash<float>{}(data.pitch_command);
        size_t h2 = std::hash<float>{}(data.roll_command);
        size_t h3 = std::hash<float>{}(data.yaw_command);
        size_t h4 = std::hash<float>{}(data.throttle_command);
        size_t h5 = std::hash<uint32_t>{}(data.mode_command);
        size_t h6 = std::hash<bool>{}(data.autopilot_engaged);
        return h1 ^ (h2 << 1) ^ (h3 << 2) ^ (h4 << 3) ^ (h5 << 4) ^ (h6 << 5);
    }
};
}  // namespace std