#ifndef ENHANCED_CHANNEL_VOTING_MECHANISM_H
#define ENHANCED_CHANNEL_VOTING_MECHANISM_H

#include "ap_types.h"
#include "redundancy_manager.h"
#include "advanced_fault_handling/byzantine_fault_tolerant_voter.h"
#include "input_data_mismatch_detector.h"
#include <memory>
#include <vector>
#include <unordered_map>
#include <chrono>
#include <optional>
#include <mutex>
#include <atomic>

namespace ap {

/**
 * @brief Voting strategy types
 */
enum class VotingStrategy {
    SIMPLE_MAJORITY,         // Basic majority voting
    WEIGHTED_AVERAGE,        // Health-weighted averaging
    MEDIAN_VOTING,           // Median value selection
    BYZANTINE_TOLERANT,      // Byzantine fault-tolerant consensus
    ADAPTIVE_VOTING,         // Strategy adapts to conditions
    SAFETY_BIASED           // Biased toward safer values
};

/**
 * @brief Voting confidence levels
 */
enum class VotingConfidence {
    HIGH,       // All channels agree
    MEDIUM,     // Minor disagreements
    LOW,        // Significant disagreements
    CRITICAL    // Major disagreements, safety risk
};

/**
 * @brief Channel voting weight factors
 */
struct ChannelWeight {
    double health_weight = 1.0;      // Based on channel health
    double reliability_weight = 1.0;  // Based on historical reliability
    double latency_weight = 1.0;     // Based on processing latency
    double accuracy_weight = 1.0;    // Based on accuracy metrics

    double getTotalWeight() const {
        return health_weight * reliability_weight * latency_weight * accuracy_weight;
    }
};

/**
 * @brief Voting result with metadata
 */
struct VotingResult {
    ControlCommands voted_commands;
    VotingStrategy strategy_used;
    VotingConfidence confidence;
    std::vector<int> participating_channels;
    std::vector<int> excluded_channels;
    std::unordered_map<int, double> channel_weights;
    double consensus_score;  // 0.0 to 1.0
    std::chrono::steady_clock::time_point voting_timestamp;
    Milliseconds voting_duration;
    std::vector<std::string> voting_notes;
};

/**
 * @brief Channel reliability metrics
 */
struct ChannelReliabilityMetrics {
    uint64_t total_votes = 0;
    uint64_t accurate_votes = 0;
    uint64_t outlier_votes = 0;
    double average_deviation = 0.0;
    double max_deviation = 0.0;
    std::chrono::steady_clock::time_point last_outlier_time;

    double getReliabilityScore() const {
        if (total_votes == 0) return 1.0;
        return static_cast<double>(accurate_votes) / total_votes;
    }
};

/**
 * @brief Voting mechanism configuration
 */
struct VotingMechanismConfig {
    VotingStrategy default_strategy = VotingStrategy::BYZANTINE_TOLERANT;
    bool enable_adaptive_strategy = true;
    bool enable_safety_bias = true;
    double outlier_threshold = 0.1;     // 10% deviation for outlier
    double consensus_threshold = 0.8;    // 80% agreement for high confidence
    int min_channels_for_voting = 2;
    Milliseconds max_voting_time = 10.0; // 10ms max voting time
    bool enable_historical_weighting = true;
    bool enable_predictive_voting = false;
};

/**
 * @brief Enhanced channel comparison and voting mechanism
 *
 * Implements sophisticated voting algorithms for selecting control commands
 * from redundant FCC channels, including Byzantine fault tolerance,
 * adaptive strategy selection, and safety-biased voting.
 *
 * Features:
 * - Multiple voting strategies with automatic selection
 * - Byzantine fault-tolerant consensus
 * - Channel reliability tracking and weighting
 * - Safety-biased voting for critical situations
 * - Real-time voting performance monitoring
 * - Historical accuracy tracking
 *
 * Requirements addressed:
 * - FCC-1.3.2: Channel comparison and voting mechanisms
 * - FCC-1.3.1: Support for dual and triple redundancy
 *
 * DAL: A (safety-critical)
 */
class EnhancedChannelVotingMechanism {
public:
    /**
     * @brief Constructor
     * @param config Voting mechanism configuration
     */
    explicit EnhancedChannelVotingMechanism(const VotingMechanismConfig& config);

    ~EnhancedChannelVotingMechanism() = default;

    /**
     * @brief Initialize the voting mechanism
     * @param num_channels Number of channels in the system
     * @return Status code
     */
    StatusCode initialize(int num_channels);

    /**
     * @brief Vote on control commands from multiple channels
     * @param channel_commands Commands from each channel
     * @param channel_data Cross-channel data for each channel
     * @param active_channels List of active channel IDs
     * @param mismatch_info Input data mismatch information
     * @return Voting result with selected commands
     */
    VotingResult voteOnCommands(
        const std::vector<ControlCommands>& channel_commands,
        const std::vector<CrossChannelData>& channel_data,
        const std::vector<int>& active_channels,
        const std::vector<InputDataMismatch>& mismatch_info);

    /**
     * @brief Update channel reliability based on voting outcome
     * @param channel_id Channel ID
     * @param was_accurate Whether channel's vote was accurate
     * @param deviation Deviation from consensus
     */
    void updateChannelReliability(int channel_id, bool was_accurate, double deviation);

    /**
     * @brief Get channel reliability metrics
     * @param channel_id Channel ID
     * @return Reliability metrics
     */
    ChannelReliabilityMetrics getChannelReliability(int channel_id) const;

    /**
     * @brief Set channel weight factors
     * @param channel_id Channel ID
     * @param weight Weight factors
     */
    void setChannelWeight(int channel_id, const ChannelWeight& weight);

    /**
     * @brief Get current voting strategy
     * @return Active voting strategy
     */
    VotingStrategy getCurrentStrategy() const { return current_strategy_; }

    /**
     * @brief Force a specific voting strategy
     * @param strategy Strategy to use
     */
    void forceVotingStrategy(VotingStrategy strategy) {
        forced_strategy_ = strategy;
        use_forced_strategy_ = true;
    }

    /**
     * @brief Clear forced voting strategy
     */
    void clearForcedStrategy() {
        use_forced_strategy_ = false;
    }

    /**
     * @brief Voting performance statistics
     */
    struct VotingStatistics {
        uint64_t total_votes;
        uint64_t high_confidence_votes;
        uint64_t medium_confidence_votes;
        uint64_t low_confidence_votes;
        uint64_t critical_confidence_votes;
        std::unordered_map<VotingStrategy, uint64_t> strategy_usage;
        double average_consensus_score;
        double average_voting_time_ms;
        uint64_t byzantine_detections;
    };

    /**
     * @brief Get voting performance statistics
     * @return Performance statistics
     */
    VotingStatistics getStatistics() const;

    /**
     * @brief Reset voting statistics
     */
    void resetStatistics();

private:
    /**
     * @brief Select optimal voting strategy based on conditions
     * @param channel_commands Commands from channels
     * @param active_channels Active channel list
     * @param mismatch_info Mismatch information
     * @return Selected strategy
     */
    VotingStrategy selectVotingStrategy(
        const std::vector<ControlCommands>& channel_commands,
        const std::vector<int>& active_channels,
        const std::vector<InputDataMismatch>& mismatch_info);

    /**
     * @brief Perform simple majority voting
     * @param commands Channel commands
     * @param active_channels Active channels
     * @return Voted commands
     */
    ControlCommands performSimpleMajorityVoting(
        const std::vector<ControlCommands>& commands,
        const std::vector<int>& active_channels);

    /**
     * @brief Perform weighted average voting
     * @param commands Channel commands
     * @param active_channels Active channels
     * @return Voted commands
     */
    ControlCommands performWeightedAverageVoting(
        const std::vector<ControlCommands>& commands,
        const std::vector<int>& active_channels);

    /**
     * @brief Perform median voting
     * @param commands Channel commands
     * @param active_channels Active channels
     * @return Voted commands
     */
    ControlCommands performMedianVoting(
        const std::vector<ControlCommands>& commands,
        const std::vector<int>& active_channels);

    /**
     * @brief Perform Byzantine fault-tolerant voting
     * @param commands Channel commands
     * @param channel_data Cross-channel data
     * @param active_channels Active channels
     * @return Voted commands
     */
    ControlCommands performByzantineVoting(
        const std::vector<ControlCommands>& commands,
        const std::vector<CrossChannelData>& channel_data,
        const std::vector<int>& active_channels);

    /**
     * @brief Apply safety bias to voting
     * @param commands Channel commands
     * @return Safety-biased commands
     */
    ControlCommands applySafetyBias(const std::vector<ControlCommands>& commands);

    /**
     * @brief Calculate consensus score
     * @param commands Channel commands
     * @param voted_command Selected command
     * @return Consensus score (0.0 to 1.0)
     */
    double calculateConsensusScore(
        const std::vector<ControlCommands>& commands,
        const ControlCommands& voted_command);

    /**
     * @brief Determine voting confidence
     * @param consensus_score Consensus score
     * @param mismatch_count Number of mismatches
     * @return Confidence level
     */
    VotingConfidence determineConfidence(
        double consensus_score,
        size_t mismatch_count);

    /**
     * @brief Check if a channel is producing outlier values
     * @param channel_id Channel ID
     * @param command Channel's command
     * @param all_commands All channel commands
     * @return true if outlier detected
     */
    bool isOutlier(
        int channel_id,
        const ControlCommands& command,
        const std::vector<ControlCommands>& all_commands);

    /**
     * @brief Calculate command deviation from reference
     * @param cmd1 First command
     * @param cmd2 Reference command
     * @return Maximum deviation
     */
    double calculateCommandDeviation(
        const ControlCommands& cmd1,
        const ControlCommands& cmd2);

    /**
     * @brief Update voting statistics
     * @param result Voting result
     */
    void updateStatistics(const VotingResult& result);

    // Configuration
    VotingMechanismConfig config_;
    int num_channels_;

    // Current state
    std::atomic<VotingStrategy> current_strategy_;
    VotingStrategy forced_strategy_;
    std::atomic<bool> use_forced_strategy_;

    // Channel tracking
    mutable std::mutex mutex_;
    std::unordered_map<int, ChannelWeight> channel_weights_;
    std::unordered_map<int, ChannelReliabilityMetrics> channel_reliability_;

    // Byzantine voter
    using FCCByzantineVoter = fault_handling::ByzantineFaultTolerantVoter<ControlCommands>;
    std::unique_ptr<FCCByzantineVoter> byzantine_voter_;

    // Statistics
    VotingStatistics statistics_;
    std::chrono::steady_clock::time_point last_vote_time_;

    // Safety parameters
    static constexpr double SAFE_PITCH_LIMIT = 15.0;    // degrees
    static constexpr double SAFE_ROLL_LIMIT = 30.0;     // degrees
    static constexpr double SAFE_THROTTLE_CHANGE = 10.0; // percent per cycle
};

/**
 * @brief Predictive voting analyzer
 *
 * Analyzes voting patterns to predict future voting outcomes
 * and detect potential issues before they occur.
 */
/**
 * @brief System conditions for predictive voting analysis
 */
struct SystemConditions {
    FlightPhase flight_phase = FlightPhase::CRUISE;
    double turbulence_level = 0.0;
    double sensor_noise_level = 0.0;
    bool high_workload = false;
    bool high_turbulence = false;
    bool critical_phase = false;
};

class PredictiveVotingAnalyzer {
public:
    /**
     * @brief Voting trend information
     */
    struct VotingTrend {
        int channel_id;
        double deviation_trend;      // Increasing/decreasing deviation
        double reliability_trend;    // Improving/degrading reliability
        double predicted_reliability_1min;
        double predicted_reliability_5min;
        bool likely_to_fail;
        std::string trend_description;
    };

    /**
     * @brief Analyze voting history and predict trends
     * @param voting_history Recent voting results
     * @return Trends for each channel
     */
    std::vector<VotingTrend> analyzeVotingTrends(
        const std::vector<VotingResult>& voting_history);

    /**
     * @brief Predict optimal voting strategy for next cycle
     * @param current_conditions Current system conditions
     * @param voting_history Recent voting results
     * @return Recommended voting strategy
     */
    VotingStrategy predictOptimalStrategy(
        const SystemConditions& current_conditions,
        const std::vector<VotingResult>& voting_history);

private:
    // Trend analysis parameters
    static constexpr size_t MIN_HISTORY_SIZE = 10;
    static constexpr double TREND_SIGNIFICANCE_THRESHOLD = 0.1;
};

} // namespace ap

#endif // ENHANCED_CHANNEL_VOTING_MECHANISM_H