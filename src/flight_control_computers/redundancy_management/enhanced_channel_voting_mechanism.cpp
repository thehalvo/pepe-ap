#include "enhanced_channel_voting_mechanism.h"
#include "logger.h"
#include "multi_fcc_hardware_architecture.h"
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
    if (num_channels < 2 || config_.min_channels_for_voting < 2 ||
        config_.min_channels_for_voting > num_channels ||
        !std::isfinite(config_.max_voting_time) || config_.max_voting_time <= 0.0 ||
        !std::isfinite(config_.outlier_threshold) || config_.outlier_threshold < 0.0 ||
        config_.outlier_threshold > 1.0 || !std::isfinite(config_.consensus_threshold) ||
        config_.consensus_threshold < 0.0 || config_.consensus_threshold > 1.0) {
        AP_FCC_ERROR(FCCErrors::INVALID_CONFIGURATION,
                    "Invalid channel voting configuration");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    num_channels_ = num_channels;

    // Initialize channel weights and reliability
    for (int i = 0; i < num_channels; i++) {
        channel_weights_[i] = ChannelWeight{};
        channel_reliability_[i] = ChannelReliabilityMetrics{};
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Enhanced voting mechanism initialized for " +
                std::to_string(num_channels) + " channels");

    return StatusCode::OK;
}

ChannelVotingResult EnhancedChannelVotingMechanism::voteOnCommands(
    const std::vector<ControlCommands>& channel_commands,
    const std::vector<CrossChannelData>& channel_data,
    const std::vector<int>& active_channels,
    const std::vector<InputDataMismatch>& mismatch_info) {

    auto voting_start = std::chrono::steady_clock::now();
    ChannelVotingResult result;

    const auto usable = [](const ControlCommands& command) {
        return command.valid && std::abs(command.elevator) <= 1.0 &&
               std::abs(command.aileron) <= 1.0 && std::abs(command.rudder) <= 1.0 &&
               command.throttle >= 0.0 && command.throttle <= 1.0;
    };
    std::lock_guard<std::mutex> lock(mutex_);
    if (channel_commands.size() != active_channels.size() ||
        channel_data.size() != active_channels.size() ||
        active_channels.size() > static_cast<size_t>(num_channels_) ||
        active_channels.size() < static_cast<size_t>(config_.min_channels_for_voting)) {
        return result;
    }
    for (size_t i = 0; i < active_channels.size(); ++i) {
        const int id = active_channels[i];
        const auto& command = channel_commands[i];
        const auto& peer = channel_data[i];
        if (id < 0 || id >= num_channels_ ||
            std::find(active_channels.begin(), active_channels.begin() + i, id) != active_channels.begin() + i ||
            !usable(command) || !peer.valid || !peer.commands.valid || peer.input_sequence == 0 ||
            peer.input_sequence != channel_data.front().input_sequence ||
            command.elevator != peer.commands.elevator || command.aileron != peer.commands.aileron ||
            command.rudder != peer.commands.rudder || command.throttle != peer.commands.throttle) {
            return result;
        }
    }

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
                channel_commands, active_channels);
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
    if (!usable(result.voted_commands)) {
        result.voted_commands = {};
        result.participating_channels.clear();
        return result;
    }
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
        auto safe_commands = applySafetyBias(channel_commands);
        if (safe_commands.elevator != result.voted_commands.elevator ||
            safe_commands.aileron != result.voted_commands.aileron ||
            safe_commands.rudder != result.voted_commands.rudder ||
            safe_commands.throttle != result.voted_commands.throttle) {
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
    result.valid = true;

    return result;
}

ControlCommands EnhancedChannelVotingMechanism::performWeightedAverageVoting(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, "Performing weighted average voting");

    ControlCommands result = {};
    double total_weight = 0.0;
    size_t contributors = 0;

    for (size_t i = 0; i < commands.size() && i < active_channels.size(); i++) {
        int channel_id = active_channels[i];
        const auto& cmd = commands[i];

        if (commands.size() > 2 && isOutlier(channel_id, cmd, commands)) continue;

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

        if (!std::isfinite(weight) || weight <= 0.0) continue;
        ++contributors;
        result.elevator += cmd.elevator * weight;
        result.aileron += cmd.aileron * weight;
        result.rudder += cmd.rudder * weight;
        result.throttle += cmd.throttle * weight;

        total_weight += weight;
    }

    // Normalize by total weight
    if (contributors >= static_cast<size_t>(config_.min_channels_for_voting) &&
        std::isfinite(total_weight) && total_weight > 0.0) {
        result.elevator /= total_weight;
        result.aileron /= total_weight;
        result.rudder /= total_weight;
        result.throttle /= total_weight;
        result.valid = true;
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
    result.valid = true;

    return result;
}

ControlCommands EnhancedChannelVotingMechanism::performByzantineVoting(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {

    std::vector<VotingData> ballots;
    ballots.reserve(active_channels.size());
    for (size_t i = 0; i < active_channels.size(); ++i) {
        ballots.push_back({static_cast<size_t>(active_channels[i]), commands[i], 1.0, true});
    }

    ByzantineFaultTolerantVoter voter;
    const auto decision = voter.vote(ballots, VotingAlgorithm::ANALYTICAL_REDUNDANCY);
    if (!decision.consensus_reached) return {};
    if (!decision.disagreeing_channels.empty()) ++statistics_.byzantine_detections;
    return decision.voted_commands;
}

ControlCommands EnhancedChannelVotingMechanism::applySafetyBias(
    const std::vector<ControlCommands>& commands) {

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, "Applying safety bias to commands");

    if (commands.empty()) return {};
    // The mixer owns physical limits. Select the least surface demand in
    // normalized units and use the median thrust request across peers.
    ControlCommands result = performMedianVoting(commands, {});
    for (const auto& command : commands) {
        const auto reduce = [](double current, double requested) {
            if (current * requested < 0.0) return 0.0;
            return std::abs(requested) < std::abs(current) ? requested : current;
        };
        result.elevator = reduce(result.elevator, command.elevator);
        result.aileron = reduce(result.aileron, command.aileron);
        result.rudder = reduce(result.rudder, command.rudder);
    }
    return result;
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

void EnhancedChannelVotingMechanism::updateStatistics(const ChannelVotingResult& result) {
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
    const std::vector<ChannelVotingResult>& voting_history) {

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
    const std::vector<ChannelVotingResult>& voting_history) {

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