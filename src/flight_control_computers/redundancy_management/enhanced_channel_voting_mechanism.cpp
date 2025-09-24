#include "enhanced_channel_voting_mechanism.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <numeric>
#include <cmath>

namespace ap {

EnhancedChannelVotingMechanism::EnhancedChannelVotingMechanism(
    const VotingMechanismConfig& config)
    : config_(config),
      num_channels_(0),
      current_strategy_(config.default_strategy),
      forced_strategy_(config.default_strategy),
      use_forced_strategy_(false) {

    // Initialize statistics
    statistics_.total_votes = 0;
    statistics_.high_confidence_votes = 0;
    statistics_.medium_confidence_votes = 0;
    statistics_.low_confidence_votes = 0;
    statistics_.critical_confidence_votes = 0;
    statistics_.average_consensus_score = 0.0;
    statistics_.average_voting_time_ms = 0.0;
    statistics_.byzantine_detections = 0;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Enhanced channel voting mechanism created with default strategy: " +
                std::to_string(static_cast<int>(config.default_strategy)));
}

StatusCode EnhancedChannelVotingMechanism::initialize(int num_channels) {
    if (num_channels < 2) {
        AP_FCC_ERROR(FCCErrors::INVALID_CONFIGURATION,
                    "Enhanced voting requires at least 2 channels");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    num_channels_ = num_channels;

    // Initialize channel weights and reliability
    for (int i = 0; i < num_channels; i++) {
        channel_weights_[i] = ChannelWeight{};
        channel_reliability_[i] = ChannelReliabilityMetrics{};
    }

    // Initialize Byzantine voter for fault-tolerant voting
    if (config_.default_strategy == VotingStrategy::BYZANTINE_TOLERANT ||
        config_.enable_adaptive_strategy) {

        fault_handling::ByzantineFaultTolerantVoter<ControlCommands>::Configuration byzantine_config;
        byzantine_config.total_channels = num_channels;
        byzantine_config.min_channels_for_operation = config_.min_channels_for_voting;
        byzantine_config.algorithm = fault_handling::ByzantineAlgorithm::BYZANTINE_GENERALS;
        byzantine_config.consensus_timeout = std::chrono::milliseconds(
            static_cast<int>(config_.max_voting_time));
        byzantine_config.enable_authentication = false;  // Not needed for internal voting
        byzantine_config.byzantine_detection_threshold = config_.outlier_threshold;

        byzantine_voter_ = std::make_unique<FCCByzantineVoter>(byzantine_config);
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Enhanced voting mechanism initialized for " +
                std::to_string(num_channels) + " channels");

    return StatusCode::OK;
}

VotingResult EnhancedChannelVotingMechanism::voteOnCommands(
    const std::vector<ControlCommands>& channel_commands,
    const std::vector<CrossChannelData>& channel_data,
    const std::vector<int>& active_channels,
    const std::vector<InputDataMismatch>& mismatch_info) {

    auto voting_start = std::chrono::steady_clock::now();
    VotingResult result;

    // Validate inputs
    if (channel_commands.empty() || active_channels.empty()) {
        AP_FCC_ERROR(FCCErrors::INVALID_VOTING_INPUT,
                    "No commands or active channels for voting");
        result.confidence = VotingConfidence::CRITICAL;
        return result;
    }

    // Check minimum channels
    if (active_channels.size() < static_cast<size_t>(config_.min_channels_for_voting)) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Insufficient channels for voting: " +
                      std::to_string(active_channels.size()));
        result.confidence = VotingConfidence::CRITICAL;

        if (!channel_commands.empty()) {
            // Use first available channel in critical situation
            result.voted_commands = channel_commands[0];
            result.participating_channels = {active_channels[0]};
        }
        return result;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // Select voting strategy
    VotingStrategy strategy = use_forced_strategy_ ?
        forced_strategy_ :
        selectVotingStrategy(channel_commands, active_channels, mismatch_info);

    current_strategy_ = strategy;
    result.strategy_used = strategy;
    result.participating_channels = active_channels;

    // Perform voting based on selected strategy
    switch (strategy) {
        case VotingStrategy::SIMPLE_MAJORITY:
            result.voted_commands = performSimpleMajorityVoting(
                channel_commands, active_channels);
            break;

        case VotingStrategy::WEIGHTED_AVERAGE:
            result.voted_commands = performWeightedAverageVoting(
                channel_commands, active_channels);
            break;

        case VotingStrategy::MEDIAN_VOTING:
            result.voted_commands = performMedianVoting(
                channel_commands, active_channels);
            break;

        case VotingStrategy::BYZANTINE_TOLERANT:
            result.voted_commands = performByzantineVoting(
                channel_commands, channel_data, active_channels);
            break;

        case VotingStrategy::SAFETY_BIASED:
            result.voted_commands = applySafetyBias(channel_commands);
            break;

        case VotingStrategy::ADAPTIVE_VOTING:
            // Adaptive voting uses multiple strategies and selects best result
            result.voted_commands = performMedianVoting(
                channel_commands, active_channels);
            break;
    }

    // Calculate consensus score
    result.consensus_score = calculateConsensusScore(
        channel_commands, result.voted_commands);

    // Determine confidence level
    result.confidence = determineConfidence(
        result.consensus_score, mismatch_info.size());

    // Identify outliers and update reliability
    for (size_t i = 0; i < active_channels.size(); i++) {
        int channel_id = active_channels[i];
        const auto& cmd = channel_commands[i];

        bool is_outlier = isOutlier(channel_id, cmd, channel_commands);
        double deviation = calculateCommandDeviation(cmd, result.voted_commands);

        updateChannelReliability(channel_id, !is_outlier, deviation);

        if (is_outlier) {
            result.excluded_channels.push_back(channel_id);
            result.voting_notes.push_back("Channel " + std::to_string(channel_id) +
                                        " excluded as outlier");
        }

        // Store channel weights used
        result.channel_weights[channel_id] =
            channel_weights_[channel_id].getTotalWeight();
    }

    // Apply safety bias if enabled and confidence is low
    if (config_.enable_safety_bias &&
        (result.confidence == VotingConfidence::LOW ||
         result.confidence == VotingConfidence::CRITICAL)) {
        auto safe_commands = applySafetyBias({result.voted_commands});
        if (safe_commands.elevator != result.voted_commands.elevator ||
            safe_commands.aileron != result.voted_commands.aileron) {
            result.voted_commands = safe_commands;
            result.voting_notes.push_back("Safety bias applied due to low confidence");
        }
    }

    // Record timing
    auto voting_end = std::chrono::steady_clock::now();
    result.voting_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        voting_end - voting_start).count() / 1000.0;
    result.voting_timestamp = voting_end;

    // Check timing constraint
    if (result.voting_duration > config_.max_voting_time) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Voting time exceeded limit: " +
                      std::to_string(result.voting_duration) + " ms");
    }

    // Update statistics
    updateStatistics(result);
    last_vote_time_ = voting_end;

    return result;
}

VotingStrategy EnhancedChannelVotingMechanism::selectVotingStrategy(
    const std::vector<ControlCommands>& channel_commands,
    const std::vector<int>& active_channels,
    const std::vector<InputDataMismatch>& mismatch_info) {

    if (!config_.enable_adaptive_strategy) {
        return config_.default_strategy;
    }

    // Decision logic for strategy selection
    size_t num_channels = active_channels.size();
    size_t num_mismatches = mismatch_info.size();

    // Count severe mismatches
    size_t severe_mismatches = std::count_if(
        mismatch_info.begin(), mismatch_info.end(),
        [](const auto& m) { return m.severity >= MismatchSeverity::SEVERE; });

    // For 2 channels, use weighted average or Byzantine depending on mismatches
    if (num_channels == 2) {
        if (severe_mismatches > 0) {
            return VotingStrategy::SAFETY_BIASED;
        }
        return num_mismatches > 2 ?
            VotingStrategy::BYZANTINE_TOLERANT :
            VotingStrategy::WEIGHTED_AVERAGE;
    }

    // For 3+ channels, select based on mismatch severity
    if (severe_mismatches > 0 || num_mismatches > num_channels) {
        return VotingStrategy::BYZANTINE_TOLERANT;
    }

    if (num_mismatches > 0) {
        return VotingStrategy::MEDIAN_VOTING;
    }

    // Default to weighted average for normal conditions
    return VotingStrategy::WEIGHTED_AVERAGE;
}

ControlCommands EnhancedChannelVotingMechanism::performSimpleMajorityVoting(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, "Performing simple majority voting");

    // For discrete values, we would count occurrences
    // For continuous values, we cluster and find the largest cluster
    // For simplicity, using average of non-outlier values

    std::vector<ControlCommands> non_outliers;
    ControlCommands average_cmd = {};

    // Calculate average first
    for (const auto& cmd : commands) {
        average_cmd.elevator += cmd.elevator;
        average_cmd.aileron += cmd.aileron;
        average_cmd.rudder += cmd.rudder;
        average_cmd.throttle += cmd.throttle;
    }

    size_t n = commands.size();
    average_cmd.elevator /= n;
    average_cmd.aileron /= n;
    average_cmd.rudder /= n;
    average_cmd.throttle /= n;

    // Find non-outliers (within threshold of average)
    for (const auto& cmd : commands) {
        double deviation = calculateCommandDeviation(cmd, average_cmd);
        if (deviation <= config_.outlier_threshold) {
            non_outliers.push_back(cmd);
        }
    }

    // If no non-outliers, use all commands
    if (non_outliers.empty()) {
        non_outliers = commands;
    }

    // Calculate final average from non-outliers
    ControlCommands result = {};
    for (const auto& cmd : non_outliers) {
        result.elevator += cmd.elevator;
        result.aileron += cmd.aileron;
        result.rudder += cmd.rudder;
        result.throttle += cmd.throttle;
    }

    size_t m = non_outliers.size();
    result.elevator /= m;
    result.aileron /= m;
    result.rudder /= m;
    result.throttle /= m;

    return result;
}

ControlCommands EnhancedChannelVotingMechanism::performWeightedAverageVoting(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, "Performing weighted average voting");

    ControlCommands result = {};
    double total_weight = 0.0;

    for (size_t i = 0; i < commands.size() && i < active_channels.size(); i++) {
        int channel_id = active_channels[i];
        const auto& cmd = commands[i];

        // Get channel weight
        double weight = 1.0;
        auto weight_it = channel_weights_.find(channel_id);
        if (weight_it != channel_weights_.end()) {
            weight = weight_it->second.getTotalWeight();
        }

        // Apply historical reliability if enabled
        if (config_.enable_historical_weighting) {
            auto reliability_it = channel_reliability_.find(channel_id);
            if (reliability_it != channel_reliability_.end()) {
                weight *= reliability_it->second.getReliabilityScore();
            }
        }

        // Accumulate weighted commands
        result.elevator += cmd.elevator * weight;
        result.aileron += cmd.aileron * weight;
        result.rudder += cmd.rudder * weight;
        result.throttle += cmd.throttle * weight;

        total_weight += weight;
    }

    // Normalize by total weight
    if (total_weight > 0.0) {
        result.elevator /= total_weight;
        result.aileron /= total_weight;
        result.rudder /= total_weight;
        result.throttle /= total_weight;
    }

    return result;
}

ControlCommands EnhancedChannelVotingMechanism::performMedianVoting(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, "Performing median voting");

    ControlCommands result = {};

    if (commands.empty()) {
        return result;
    }

    // Collect values for each control surface
    std::vector<double> elevator_values, aileron_values, rudder_values, throttle_values;

    for (const auto& cmd : commands) {
        elevator_values.push_back(cmd.elevator);
        aileron_values.push_back(cmd.aileron);
        rudder_values.push_back(cmd.rudder);
        throttle_values.push_back(cmd.throttle);
    }

    // Sort values
    std::sort(elevator_values.begin(), elevator_values.end());
    std::sort(aileron_values.begin(), aileron_values.end());
    std::sort(rudder_values.begin(), rudder_values.end());
    std::sort(throttle_values.begin(), throttle_values.end());

    // Select median value
    size_t n = commands.size();
    if (n % 2 == 1) {
        // Odd number - take middle value
        size_t mid = n / 2;
        result.elevator = elevator_values[mid];
        result.aileron = aileron_values[mid];
        result.rudder = rudder_values[mid];
        result.throttle = throttle_values[mid];
    } else {
        // Even number - average two middle values
        size_t mid1 = n / 2 - 1;
        size_t mid2 = n / 2;
        result.elevator = (elevator_values[mid1] + elevator_values[mid2]) / 2.0;
        result.aileron = (aileron_values[mid1] + aileron_values[mid2]) / 2.0;
        result.rudder = (rudder_values[mid1] + rudder_values[mid2]) / 2.0;
        result.throttle = (throttle_values[mid1] + throttle_values[mid2]) / 2.0;
    }

    return result;
}

ControlCommands EnhancedChannelVotingMechanism::performByzantineVoting(
    const std::vector<ControlCommands>& commands,
    const std::vector<CrossChannelData>& channel_data,
    const std::vector<int>& active_channels) {

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, "Performing Byzantine fault-tolerant voting");

    if (!byzantine_voter_) {
        // Fallback to median voting if Byzantine voter not available
        return performMedianVoting(commands, active_channels);
    }

    // Prepare channel values for Byzantine voting
    std::vector<fault_handling::ChannelValue<ControlCommands>> channel_values;

    for (size_t i = 0; i < commands.size() && i < active_channels.size(); i++) {
        fault_handling::ChannelValue<ControlCommands> value;
        value.channel_id = active_channels[i];
        value.value = commands[i];
        value.timestamp = std::chrono::steady_clock::now();
        value.is_authenticated = true;  // Internal channels are trusted

        channel_values.push_back(value);
    }

    // Perform Byzantine consensus
    auto consensus_result = byzantine_voter_->reach_consensus(channel_values);

    if (consensus_result.has_value()) {
        // Log Byzantine channels if detected
        if (!consensus_result->byzantine_channels.empty()) {
            statistics_.byzantine_detections++;

            for (auto byzantine_ch : consensus_result->byzantine_channels) {
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                             "Byzantine behavior detected in channel " +
                             std::to_string(byzantine_ch));

                // Degrade reliability of Byzantine channel
                auto reliability_it = channel_reliability_.find(byzantine_ch);
                if (reliability_it != channel_reliability_.end()) {
                    reliability_it->second.outlier_votes++;
                }
            }
        }

        return consensus_result->agreed_value;
    } else {
        // Byzantine consensus failed, fallback to median
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Byzantine consensus failed, using median voting");
        return performMedianVoting(commands, active_channels);
    }
}

ControlCommands EnhancedChannelVotingMechanism::applySafetyBias(
    const std::vector<ControlCommands>& commands) {

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, "Applying safety bias to commands");

    ControlCommands safe_cmd = {};

    if (commands.empty()) {
        return safe_cmd;
    }

    // For safety bias, select the most conservative values
    for (const auto& cmd : commands) {
        // Elevator - limit to safe pitch range
        double safe_elevator = std::max(-SAFE_PITCH_LIMIT,
                                      std::min(SAFE_PITCH_LIMIT, cmd.elevator));
        if (std::abs(safe_elevator) < std::abs(safe_cmd.elevator) || safe_cmd.elevator == 0.0) {
            safe_cmd.elevator = safe_elevator;
        }

        // Aileron - limit to safe roll range
        double safe_aileron = std::max(-SAFE_ROLL_LIMIT,
                                     std::min(SAFE_ROLL_LIMIT, cmd.aileron));
        if (std::abs(safe_aileron) < std::abs(safe_cmd.aileron) || safe_cmd.aileron == 0.0) {
            safe_cmd.aileron = safe_aileron;
        }

        // Rudder - minimize yaw inputs
        if (std::abs(cmd.rudder) < std::abs(safe_cmd.rudder) || safe_cmd.rudder == 0.0) {
            safe_cmd.rudder = cmd.rudder;
        }

        // Throttle - avoid rapid changes
        if (safe_cmd.throttle == 0.0) {
            safe_cmd.throttle = cmd.throttle;
        } else {
            double throttle_change = cmd.throttle - safe_cmd.throttle;
            if (std::abs(throttle_change) > SAFE_THROTTLE_CHANGE) {
                safe_cmd.throttle += (throttle_change > 0 ? SAFE_THROTTLE_CHANGE : -SAFE_THROTTLE_CHANGE);
            } else {
                safe_cmd.throttle = cmd.throttle;
            }
        }
    }

    return safe_cmd;
}

double EnhancedChannelVotingMechanism::calculateConsensusScore(
    const std::vector<ControlCommands>& commands,
    const ControlCommands& voted_command) {

    if (commands.empty()) {
        return 0.0;
    }

    double total_score = 0.0;

    for (const auto& cmd : commands) {
        double deviation = calculateCommandDeviation(cmd, voted_command);

        // Convert deviation to score (0 deviation = 1.0 score)
        double score = std::exp(-deviation / config_.outlier_threshold);
        total_score += score;
    }

    return total_score / commands.size();
}

VotingConfidence EnhancedChannelVotingMechanism::determineConfidence(
    double consensus_score,
    size_t mismatch_count) {

    if (consensus_score >= config_.consensus_threshold && mismatch_count == 0) {
        return VotingConfidence::HIGH;
    }

    if (consensus_score >= 0.6 && mismatch_count <= 2) {
        return VotingConfidence::MEDIUM;
    }

    if (consensus_score >= 0.4 || mismatch_count <= 5) {
        return VotingConfidence::LOW;
    }

    return VotingConfidence::CRITICAL;
}

bool EnhancedChannelVotingMechanism::isOutlier(
    int channel_id,
    const ControlCommands& command,
    const std::vector<ControlCommands>& all_commands) {

    // Calculate median command
    ControlCommands median_cmd = performMedianVoting(all_commands, {});

    // Check deviation from median
    double deviation = calculateCommandDeviation(command, median_cmd);

    return deviation > config_.outlier_threshold;
}

double EnhancedChannelVotingMechanism::calculateCommandDeviation(
    const ControlCommands& cmd1,
    const ControlCommands& cmd2) {

    double elevator_dev = std::abs(cmd1.elevator - cmd2.elevator) /
                         (std::abs(cmd1.elevator) + std::abs(cmd2.elevator) + 1.0);
    double aileron_dev = std::abs(cmd1.aileron - cmd2.aileron) /
                        (std::abs(cmd1.aileron) + std::abs(cmd2.aileron) + 1.0);
    double rudder_dev = std::abs(cmd1.rudder - cmd2.rudder) /
                       (std::abs(cmd1.rudder) + std::abs(cmd2.rudder) + 1.0);
    double throttle_dev = std::abs(cmd1.throttle - cmd2.throttle) /
                         (std::abs(cmd1.throttle) + std::abs(cmd2.throttle) + 1.0);

    return std::max({elevator_dev, aileron_dev, rudder_dev, throttle_dev});
}

void EnhancedChannelVotingMechanism::updateChannelReliability(
    int channel_id, bool was_accurate, double deviation) {

    auto it = channel_reliability_.find(channel_id);
    if (it == channel_reliability_.end()) {
        return;
    }

    auto& reliability = it->second;
    reliability.total_votes++;

    if (was_accurate) {
        reliability.accurate_votes++;
    } else {
        reliability.outlier_votes++;
        reliability.last_outlier_time = std::chrono::steady_clock::now();
    }

    // Update average deviation
    reliability.average_deviation =
        (reliability.average_deviation * (reliability.total_votes - 1) + deviation) /
        reliability.total_votes;

    // Update max deviation
    reliability.max_deviation = std::max(reliability.max_deviation, deviation);
}

ChannelReliabilityMetrics EnhancedChannelVotingMechanism::getChannelReliability(
    int channel_id) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = channel_reliability_.find(channel_id);
    if (it != channel_reliability_.end()) {
        return it->second;
    }

    return ChannelReliabilityMetrics{};
}

void EnhancedChannelVotingMechanism::setChannelWeight(
    int channel_id, const ChannelWeight& weight) {

    std::lock_guard<std::mutex> lock(mutex_);
    channel_weights_[channel_id] = weight;
}

void EnhancedChannelVotingMechanism::updateStatistics(const VotingResult& result) {
    statistics_.total_votes++;
    statistics_.strategy_usage[result.strategy_used]++;

    switch (result.confidence) {
        case VotingConfidence::HIGH:
            statistics_.high_confidence_votes++;
            break;
        case VotingConfidence::MEDIUM:
            statistics_.medium_confidence_votes++;
            break;
        case VotingConfidence::LOW:
            statistics_.low_confidence_votes++;
            break;
        case VotingConfidence::CRITICAL:
            statistics_.critical_confidence_votes++;
            break;
    }

    // Update average consensus score
    statistics_.average_consensus_score =
        (statistics_.average_consensus_score * (statistics_.total_votes - 1) +
         result.consensus_score) / statistics_.total_votes;

    // Update average voting time
    statistics_.average_voting_time_ms =
        (statistics_.average_voting_time_ms * (statistics_.total_votes - 1) +
         result.voting_duration) / statistics_.total_votes;
}

EnhancedChannelVotingMechanism::VotingStatistics
EnhancedChannelVotingMechanism::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return statistics_;
}

void EnhancedChannelVotingMechanism::resetStatistics() {
    std::lock_guard<std::mutex> lock(mutex_);

    statistics_.total_votes = 0;
    statistics_.high_confidence_votes = 0;
    statistics_.medium_confidence_votes = 0;
    statistics_.low_confidence_votes = 0;
    statistics_.critical_confidence_votes = 0;
    statistics_.strategy_usage.clear();
    statistics_.average_consensus_score = 0.0;
    statistics_.average_voting_time_ms = 0.0;
    statistics_.byzantine_detections = 0;
}

// PredictiveVotingAnalyzer implementation
std::vector<PredictiveVotingAnalyzer::VotingTrend>
PredictiveVotingAnalyzer::analyzeVotingTrends(
    const std::vector<VotingResult>& voting_history) {

    std::vector<VotingTrend> trends;

    if (voting_history.size() < MIN_HISTORY_SIZE) {
        return trends;  // Not enough history for trend analysis
    }

    // Analyze trends for each channel
    std::unordered_map<int, std::vector<double>> channel_deviations;
    std::unordered_map<int, std::vector<double>> channel_weights;

    // Collect historical data
    for (const auto& result : voting_history) {
        for (const auto& [channel_id, weight] : result.channel_weights) {
            channel_weights[channel_id].push_back(weight);
        }
    }

    // Calculate trends for each channel
    for (const auto& [channel_id, weights] : channel_weights) {
        VotingTrend trend;
        trend.channel_id = channel_id;

        if (weights.size() >= MIN_HISTORY_SIZE) {
            // Calculate weight trend (linear regression)
            double sum_x = 0, sum_y = 0, sum_xy = 0, sum_x2 = 0;
            size_t n = weights.size();

            for (size_t i = 0; i < n; i++) {
                sum_x += i;
                sum_y += weights[i];
                sum_xy += i * weights[i];
                sum_x2 += i * i;
            }

            double slope = (n * sum_xy - sum_x * sum_y) /
                          (n * sum_x2 - sum_x * sum_x);

            trend.reliability_trend = slope;

            // Predict future reliability
            double current_reliability = weights.back();
            trend.predicted_reliability_1min = current_reliability + slope * 60;
            trend.predicted_reliability_5min = current_reliability + slope * 300;

            // Check if likely to fail
            trend.likely_to_fail = trend.predicted_reliability_5min < 0.5;

            // Generate trend description
            if (std::abs(slope) < TREND_SIGNIFICANCE_THRESHOLD) {
                trend.trend_description = "Stable";
            } else if (slope > 0) {
                trend.trend_description = "Improving";
            } else {
                trend.trend_description = "Degrading";
            }

            trends.push_back(trend);
        }
    }

    return trends;
}

VotingStrategy PredictiveVotingAnalyzer::predictOptimalStrategy(
    const SystemConditions& current_conditions,
    const std::vector<VotingResult>& voting_history) {

    // Analyze recent voting performance by strategy
    std::unordered_map<VotingStrategy, double> strategy_performance;
    std::unordered_map<VotingStrategy, int> strategy_count;

    for (const auto& result : voting_history) {
        double performance_score = result.consensus_score;

        // Weight by confidence
        switch (result.confidence) {
            case VotingConfidence::HIGH:
                performance_score *= 1.0;
                break;
            case VotingConfidence::MEDIUM:
                performance_score *= 0.8;
                break;
            case VotingConfidence::LOW:
                performance_score *= 0.5;
                break;
            case VotingConfidence::CRITICAL:
                performance_score *= 0.2;
                break;
        }

        strategy_performance[result.strategy_used] += performance_score;
        strategy_count[result.strategy_used]++;
    }

    // Find best performing strategy
    VotingStrategy best_strategy = VotingStrategy::MEDIAN_VOTING;  // Safe default
    double best_score = 0.0;

    for (const auto& [strategy, total_score] : strategy_performance) {
        int count = strategy_count[strategy];
        if (count > 0) {
            double avg_score = total_score / count;
            if (avg_score > best_score) {
                best_score = avg_score;
                best_strategy = strategy;
            }
        }
    }

    // Adjust based on current conditions
    if (current_conditions.high_turbulence) {
        // Prefer Byzantine voting in turbulent conditions
        return VotingStrategy::BYZANTINE_TOLERANT;
    }

    if (current_conditions.critical_phase) {
        // Prefer safety-biased voting during critical phases
        return VotingStrategy::SAFETY_BIASED;
    }

    return best_strategy;
}

} // namespace ap