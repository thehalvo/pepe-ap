#include "enhanced_automatic_switchover_logic.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

EnhancedAutomaticSwitchoverLogic::EnhancedAutomaticSwitchoverLogic(
    const EnhancedSwitchoverConfig& config)
    : config_(config),
      num_channels_(0),
      predictive_monitoring_enabled_(true),
      current_flight_phase_(FlightPhase::UNKNOWN) {

    last_switchover_time_ = std::chrono::steady_clock::now() -
                           std::chrono::milliseconds(static_cast<int>(
                               config.min_time_between_switches * 2));

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Enhanced automatic switchover logic created with predictive monitoring");
}

StatusCode EnhancedAutomaticSwitchoverLogic::initialize(int num_channels) {
    if (num_channels < 2) {
        AP_FCC_ERROR(FCCErrors::INVALID_CONFIGURATION,
                    "Enhanced switchover requires at least 2 channels");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(health_mutex_);

    num_channels_ = num_channels;

    // Initialize channel rankings
    channel_rankings_.clear();
    for (int i = 0; i < num_channels; i++) {
        channel_rankings_.push_back(i);
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Enhanced switchover logic initialized for " +
                std::to_string(num_channels) + " channels");

    return StatusCode::OK;
}

void EnhancedAutomaticSwitchoverLogic::updateChannelHealth(
    int channel_id,
    double health_percentage,
    const ChannelPerformanceMetrics& performance,
    int mismatch_count) {

    if (channel_id < 0 || channel_id >= num_channels_) {
        return;
    }

    std::lock_guard<std::mutex> lock(health_mutex_);

    // Create health data point
    HealthDataPoint data_point;
    data_point.health_percentage = health_percentage;
    data_point.performance = performance;
    data_point.mismatch_count = mismatch_count;
    data_point.timestamp = std::chrono::steady_clock::now();

    // Update history
    auto& history = health_history_[channel_id];
    history.push_back(data_point);

    // Limit history size
    while (history.size() > MAX_HEALTH_HISTORY_SIZE) {
        history.pop_front();
    }

    // Perform predictive analysis if enabled
    if (predictive_monitoring_enabled_ &&
        history.size() >= static_cast<size_t>(config_.min_data_points_for_prediction)) {

        PredictiveHealthAssessment assessment;
        assessment.channel_id = channel_id;
        assessment.current_health = health_percentage;
        assessment.assessment_time = data_point.timestamp;

        // Analyze trend
        assessment.trend = analyzeHealthTrend(channel_id);

        // Predict future health
        assessment.predicted_health_30s = predictFutureHealth(channel_id, 30.0);
        assessment.predicted_health_60s = predictFutureHealth(channel_id, 60.0);
        assessment.predicted_health_5min = predictFutureHealth(channel_id, 300.0);

        // Calculate failure probability
        assessment.failure_probability_1min = calculateFailureProbability(channel_id, 60.0);

        // Estimate time to failure
        if (assessment.trend == HealthTrend::DEGRADING ||
            assessment.trend == HealthTrend::CRITICAL) {

            // Linear extrapolation to failure threshold
            auto [slope, intercept] = performLinearRegression(history);
            if (slope < -config_.trend_significance_threshold) {
                double time_to_threshold = (config_.critical_health_threshold - health_percentage) / (-slope);
                assessment.time_to_failure_estimate = std::max(0.0, time_to_threshold);
            } else {
                assessment.time_to_failure_estimate = -1.0;  // Not failing
            }
        } else {
            assessment.time_to_failure_estimate = -1.0;
        }

        // Identify degradation indicators
        if (performance.average_cycle_time > 15.0) {
            assessment.degradation_indicators.push_back("High cycle time");
        }
        if (performance.cpu_utilization > 80.0) {
            assessment.degradation_indicators.push_back("High CPU usage");
        }
        if (mismatch_count > 5) {
            assessment.degradation_indicators.push_back("Frequent mismatches");
        }
        if (performance.error_count > 0) {
            assessment.degradation_indicators.push_back("Processing errors");
        }

        // Store assessment
        latest_assessments_[channel_id] = assessment;
    }

    // Update channel rankings periodically
    auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::seconds>(
            now - last_ranking_update_).count() >= 1) {
        updateChannelRankings();
        last_ranking_update_ = now;
    }
}

PredictiveHealthAssessment EnhancedAutomaticSwitchoverLogic::getPredictiveHealthAssessment(
    int channel_id) const {

    std::lock_guard<std::mutex> lock(health_mutex_);

    auto it = latest_assessments_.find(channel_id);
    if (it != latest_assessments_.end()) {
        return it->second;
    }

    // Return default assessment if none available
    PredictiveHealthAssessment default_assessment;
    default_assessment.channel_id = channel_id;
    default_assessment.current_health = 100.0;
    default_assessment.predicted_health_30s = 100.0;
    default_assessment.predicted_health_60s = 100.0;
    default_assessment.predicted_health_5min = 100.0;
    default_assessment.trend = HealthTrend::STABLE;
    default_assessment.failure_probability_1min = 0.0;
    default_assessment.time_to_failure_estimate = -1.0;
    default_assessment.assessment_time = std::chrono::steady_clock::now();

    return default_assessment;
}

SwitchoverPrediction EnhancedAutomaticSwitchoverLogic::predictSwitchoverNeed(
    int current_primary,
    int current_backup,
    const EnvironmentalConditions& environmental_conditions) {

    std::lock_guard<std::mutex> lock(health_mutex_);

    SwitchoverPrediction prediction;
    prediction.switchover_recommended = false;
    prediction.recommended_primary_channel = current_primary;
    prediction.recommended_backup_channel = current_backup;
    prediction.urgency = SwitchUrgency::LOW;
    prediction.confidence = 0.0;
    prediction.time_until_switchover = std::chrono::seconds(3600);  // Default: 1 hour

    // Get assessments for current channels
    auto primary_assessment = getPredictiveHealthAssessment(current_primary);
    auto backup_assessment = getPredictiveHealthAssessment(current_backup);

    // Calculate decision factors
    SwitchoverDecisionFactors factors;

    // Health factor
    factors.health_factor = 1.0 - (primary_assessment.current_health / 100.0);

    // Mismatch factor (from latest history)
    auto primary_history_it = health_history_.find(current_primary);
    if (primary_history_it != health_history_.end() && !primary_history_it->second.empty()) {
        double avg_mismatches = 0.0;
        int count = 0;
        for (auto it = primary_history_it->second.rbegin();
             it != primary_history_it->second.rend() && count < 10;
             ++it, ++count) {
            avg_mismatches += it->mismatch_count;
        }
        avg_mismatches /= count;
        factors.mismatch_factor = std::min(1.0, avg_mismatches / 10.0);
    }

    // Performance factor
    if (primary_history_it != health_history_.end() && !primary_history_it->second.empty()) {
        const auto& latest_perf = primary_history_it->second.back().performance;
        double perf_score = 0.0;
        if (latest_perf.average_cycle_time > 20.0) perf_score += 0.25;
        if (latest_perf.cpu_utilization > 70.0) perf_score += 0.25;
        if (latest_perf.error_count > 0) perf_score += 0.25;
        if (latest_perf.command_accuracy < 0.95) perf_score += 0.25;
        factors.performance_factor = perf_score;
    }

    // Reliability factor based on trend
    if (primary_assessment.trend == HealthTrend::CRITICAL) {
        factors.reliability_factor = 1.0;
    } else if (primary_assessment.trend == HealthTrend::DEGRADING) {
        factors.reliability_factor = 0.5;
    } else {
        factors.reliability_factor = 0.0;
    }

    // Environmental factor
    factors.environmental_factor = environmental_conditions.turbulence_level * 0.5 +
                                  (environmental_conditions.icing_conditions ? 0.25 : 0.0) +
                                  (environmental_conditions.severe_weather ? 0.25 : 0.0);

    // Apply adaptations
    if (config_.enable_environmental_adaptation) {
        factors = applyEnvironmentalAdaptation(factors, environmental_conditions);
    }
    if (config_.enable_flight_phase_adaptation) {
        factors = applyFlightPhaseAdaptation(factors, current_flight_phase_);
    }

    prediction.decision_factors = factors;

    // Determine if switchover is needed
    double overall_score = factors.getOverallScore();
    prediction.confidence = overall_score;

    if (primary_assessment.current_health < config_.critical_health_threshold) {
        prediction.switchover_recommended = true;
        prediction.urgency = SwitchUrgency::IMMEDIATE;
        prediction.primary_reason = "Channel health below critical threshold";
        prediction.time_until_switchover = std::chrono::seconds(0);
    } else if (primary_assessment.failure_probability_1min > 0.7) {
        prediction.switchover_recommended = true;
        prediction.urgency = SwitchUrgency::HIGH;
        prediction.primary_reason = "High probability of failure within 1 minute";
        prediction.time_until_switchover = std::chrono::seconds(30);
    } else if (overall_score > 0.6 &&
               primary_assessment.trend == HealthTrend::DEGRADING) {
        prediction.switchover_recommended = true;
        prediction.urgency = SwitchUrgency::MEDIUM;
        prediction.primary_reason = "Channel health degrading with high risk score";
        prediction.time_until_switchover = std::chrono::seconds(120);
    } else if (primary_assessment.predicted_health_5min < config_.warning_health_threshold &&
               backup_assessment.current_health > primary_assessment.current_health +
               config_.minimum_health_differential) {
        prediction.switchover_recommended = true;
        prediction.urgency = SwitchUrgency::LOW;
        prediction.primary_reason = "Predicted health will fall below warning threshold";
        prediction.time_until_switchover = std::chrono::seconds(300);
    }

    // Find best channel if switchover recommended
    if (prediction.switchover_recommended) {
        auto recommendations = getSwitchoverRecommendations();
        if (!recommendations.empty() && recommendations[0] != current_primary) {
            prediction.recommended_primary_channel = recommendations[0];
            if (recommendations.size() > 1) {
                prediction.recommended_backup_channel = recommendations[1];
            }
        }
    }

    return prediction;
}

ChannelSwitchDecision EnhancedAutomaticSwitchoverLogic::evaluateSwitchoverDecision(
    const std::vector<ChannelHealthInfo>& channel_info,
    const std::vector<InputDataMismatch>& mismatch_info,
    const EnvironmentalConditions& environmental_conditions) {

    ChannelSwitchDecision decision;
    decision.switch_required = false;
    decision.urgency = SwitchUrgency::LOW;

    if (channel_info.empty()) {
        return decision;
    }

    // Update health data for all channels
    for (const auto& info : channel_info) {
        ChannelPerformanceMetrics perf;
        perf.average_cycle_time = info.last_cycle_time;
        perf.cpu_utilization = 0.0;  // Would need actual data
        perf.memory_usage = 0.0;      // Would need actual data
        perf.error_count = (info.recent_fault_count > 0) ? info.recent_fault_count : 0;
        perf.warning_count = 0;
        perf.command_accuracy = 1.0;  // Would need voting data
        perf.last_update = std::chrono::steady_clock::now();

        updateChannelHealth(info.channel_id, info.health_percentage, perf,
                          static_cast<int>(mismatch_info.size()));
    }

    // Find current primary and backup
    int current_primary = -1;
    int current_backup = -1;

    for (const auto& info : channel_info) {
        if (info.status == ChannelStatus::ACTIVE) {
            if (current_primary == -1) {
                current_primary = info.channel_id;
            } else if (current_backup == -1) {
                current_backup = info.channel_id;
            }
        }
    }

    if (current_primary == -1) {
        AP_FCC_ERROR(FCCErrors::NO_ACTIVE_CHANNELS,
                    "No active primary channel found");
        return decision;
    }

    // Get prediction
    auto prediction = predictSwitchoverNeed(current_primary, current_backup,
                                          environmental_conditions);

    if (prediction.switchover_recommended) {
        // Check rate limits
        if (!checkSwitchoverRateLimits()) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Switchover recommended but rate limits exceeded");
            decision.switch_required = false;
            decision.reason = "Rate limits exceeded";
            return decision;
        }

        // Check if switchover is safe
        if (!isSwitchoverSafe(current_primary, prediction.recommended_primary_channel)) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Switchover recommended but not safe at this time");
            decision.switch_required = false;
            decision.reason = "Switchover not safe";
            return decision;
        }

        decision.switch_required = true;
        decision.current_primary = current_primary;
        decision.current_backup = current_backup;
        decision.recommended_primary = prediction.recommended_primary_channel;
        decision.recommended_backup = prediction.recommended_backup_channel;
        decision.reason = prediction.primary_reason;
        decision.urgency = prediction.urgency;
        decision.timestamp = std::chrono::steady_clock::now();
        decision.evaluation_time_ms = 0.0;  // Would need actual timing
    }

    return decision;
}

void EnhancedAutomaticSwitchoverLogic::recordSwitchoverEvent(
    const ChannelSwitchEvent& event) {

    std::lock_guard<std::mutex> lock(health_mutex_);

    switchover_history_.push_back(event);
    while (switchover_history_.size() > MAX_SWITCHOVER_HISTORY) {
        switchover_history_.pop_front();
    }

    last_switchover_time_ = event.timestamp;
    total_switchovers_++;

    if (event.success) {
        successful_switchovers_++;
    }

    if (event.urgency == SwitchUrgency::IMMEDIATE) {
        emergency_switchovers_++;
    } else if (event.reason.find("Predicted") != std::string::npos ||
               event.reason.find("predicted") != std::string::npos) {
        predictive_switchovers_++;
    }
}

std::vector<int> EnhancedAutomaticSwitchoverLogic::getSwitchoverRecommendations() const {
    std::lock_guard<std::mutex> lock(health_mutex_);
    return channel_rankings_;
}

bool EnhancedAutomaticSwitchoverLogic::isSwitchoverSafe(
    int from_channel, int to_channel) const {

    if (from_channel == to_channel) {
        return false;
    }

    // Check time since last switchover
    auto now = std::chrono::steady_clock::now();
    auto time_since_last = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_switchover_time_).count();

    if (time_since_last < config_.min_time_between_switches) {
        return false;
    }

    // Check target channel health
    auto to_assessment = getPredictiveHealthAssessment(to_channel);
    if (to_assessment.current_health < config_.warning_health_threshold) {
        return false;
    }

    // Check flight phase restrictions
    if (current_flight_phase_ == FlightPhase::TAKEOFF ||
        current_flight_phase_ == FlightPhase::LANDING) {
        // Only allow switchover if absolutely necessary
        auto from_assessment = getPredictiveHealthAssessment(from_channel);
        if (from_assessment.current_health > config_.critical_health_threshold) {
            return false;
        }
    }

    return true;
}

double EnhancedAutomaticSwitchoverLogic::getSwitchoverSuccessRate() const {
    std::lock_guard<std::mutex> lock(health_mutex_);

    if (total_switchovers_ == 0) {
        return 1.0;
    }

    return static_cast<double>(successful_switchovers_) / total_switchovers_;
}

HealthTrend EnhancedAutomaticSwitchoverLogic::analyzeHealthTrend(int channel_id) const {
    auto it = health_history_.find(channel_id);
    if (it == health_history_.end() || it->second.size() < 3) {
        return HealthTrend::STABLE;
    }

    const auto& history = it->second;

    // Calculate slope using linear regression
    auto [slope, intercept] = performLinearRegression(history);

    // Determine trend based on slope
    if (slope < -5.0) {  // Losing 5% health per second
        return HealthTrend::CRITICAL;
    } else if (slope < -1.0) {  // Losing 1% health per second
        return HealthTrend::DEGRADING;
    } else if (slope > 1.0) {  // Gaining health
        return HealthTrend::IMPROVING;
    } else {
        return HealthTrend::STABLE;
    }
}

double EnhancedAutomaticSwitchoverLogic::predictFutureHealth(
    int channel_id, double prediction_horizon) const {

    auto it = health_history_.find(channel_id);
    if (it == health_history_.end() || it->second.size() < 2) {
        return 100.0;  // Default to perfect health if no history
    }

    const auto& history = it->second;

    // Use simple linear regression for prediction
    auto [slope, intercept] = performLinearRegression(history);

    // Current time offset (last data point is at time 0)
    double current_health = history.back().health_percentage;

    // Predict future health
    double predicted_health = current_health + slope * prediction_horizon;

    // Clamp to valid range
    return std::max(0.0, std::min(100.0, predicted_health));
}

double EnhancedAutomaticSwitchoverLogic::calculateFailureProbability(
    int channel_id, double time_horizon) const {

    double predicted_health = predictFutureHealth(channel_id, time_horizon);

    // Simple probability model based on predicted health
    if (predicted_health >= config_.warning_health_threshold) {
        return 0.0;
    }

    if (predicted_health <= config_.critical_health_threshold) {
        return 1.0;
    }

    // Linear interpolation between thresholds
    double range = config_.warning_health_threshold - config_.critical_health_threshold;
    double offset = config_.warning_health_threshold - predicted_health;

    return offset / range;
}

double EnhancedAutomaticSwitchoverLogic::evaluateSwitchoverImpact(
    int from_channel, int to_channel) const {

    // Simple impact model based on channel difference
    auto from_assessment = getPredictiveHealthAssessment(from_channel);
    auto to_assessment = getPredictiveHealthAssessment(to_channel);

    double health_diff = std::abs(from_assessment.current_health -
                                 to_assessment.current_health);

    // Higher impact if switching to a less healthy channel
    if (to_assessment.current_health < from_assessment.current_health) {
        return std::min(1.0, health_diff / 50.0) * 1.5;
    }

    // Normal impact based on health difference
    return std::min(1.0, health_diff / 100.0);
}

SwitchoverDecisionFactors EnhancedAutomaticSwitchoverLogic::applyEnvironmentalAdaptation(
    const SwitchoverDecisionFactors& base_factors,
    const EnvironmentalConditions& conditions) const {

    SwitchoverDecisionFactors adapted = base_factors;

    // Increase sensitivity in adverse conditions
    if (conditions.turbulence_level > 0.5) {
        adapted.health_factor *= 1.2;
        adapted.mismatch_factor *= 1.3;
    }

    if (conditions.icing_conditions) {
        adapted.reliability_factor *= 1.5;
    }

    if (conditions.severe_weather) {
        // Be more conservative in severe weather
        adapted.health_factor *= 1.3;
        adapted.performance_factor *= 1.2;
    }

    // Normalize factors to [0, 1]
    adapted.health_factor = std::min(1.0, adapted.health_factor);
    adapted.mismatch_factor = std::min(1.0, adapted.mismatch_factor);
    adapted.reliability_factor = std::min(1.0, adapted.reliability_factor);
    adapted.performance_factor = std::min(1.0, adapted.performance_factor);

    return adapted;
}

SwitchoverDecisionFactors EnhancedAutomaticSwitchoverLogic::applyFlightPhaseAdaptation(
    const SwitchoverDecisionFactors& base_factors,
    FlightPhase phase) const {

    SwitchoverDecisionFactors adapted = base_factors;

    switch (phase) {
        case FlightPhase::TAKEOFF:
        case FlightPhase::LANDING:
            // Very conservative during critical phases
            adapted.health_factor *= 0.5;      // Less sensitive to health
            adapted.mismatch_factor *= 0.5;    // Less sensitive to mismatches
            adapted.reliability_factor *= 1.5; // More sensitive to reliability
            break;

        case FlightPhase::CLIMB:
        case FlightPhase::DESCENT:
            // Moderate adaptation
            adapted.health_factor *= 0.8;
            adapted.performance_factor *= 1.2;
            break;

        case FlightPhase::CRUISE:
            // Normal sensitivity
            break;

        default:
            break;
    }

    // Normalize factors
    adapted.health_factor = std::min(1.0, adapted.health_factor);
    adapted.mismatch_factor = std::min(1.0, adapted.mismatch_factor);
    adapted.reliability_factor = std::min(1.0, adapted.reliability_factor);
    adapted.performance_factor = std::min(1.0, adapted.performance_factor);

    return adapted;
}

bool EnhancedAutomaticSwitchoverLogic::checkSwitchoverRateLimits() const {
    std::lock_guard<std::mutex> lock(health_mutex_);

    // Count recent switchovers in the last hour
    auto one_hour_ago = std::chrono::steady_clock::now() - std::chrono::hours(1);
    int recent_switches = 0;

    for (const auto& event : switchover_history_) {
        if (event.timestamp > one_hour_ago) {
            recent_switches++;
        }
    }

    return recent_switches < config_.max_switches_per_hour;
}

void EnhancedAutomaticSwitchoverLogic::updateChannelRankings() {
    // Calculate health scores for all channels
    std::vector<std::pair<int, double>> channel_scores;

    for (int i = 0; i < num_channels_; i++) {
        double score = calculateHealthScore(i);
        channel_scores.push_back({i, score});
    }

    // Sort by score (highest first)
    std::sort(channel_scores.begin(), channel_scores.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });

    // Update rankings
    channel_rankings_.clear();
    for (const auto& [channel_id, score] : channel_scores) {
        channel_rankings_.push_back(channel_id);
    }
}

std::pair<double, double> EnhancedAutomaticSwitchoverLogic::performLinearRegression(
    const std::deque<HealthDataPoint>& data_points) const {

    if (data_points.size() < 2) {
        return {0.0, 100.0};  // No trend, perfect health
    }

    // Convert timestamps to seconds from first point
    std::vector<double> x_values, y_values;
    auto first_time = data_points.front().timestamp;

    for (const auto& point : data_points) {
        double time_offset = std::chrono::duration<double>(
            point.timestamp - first_time).count();
        x_values.push_back(time_offset);
        y_values.push_back(point.health_percentage);
    }

    // Calculate means
    double mean_x = std::accumulate(x_values.begin(), x_values.end(), 0.0) /
                   x_values.size();
    double mean_y = std::accumulate(y_values.begin(), y_values.end(), 0.0) /
                   y_values.size();

    // Calculate slope and intercept
    double numerator = 0.0;
    double denominator = 0.0;

    for (size_t i = 0; i < x_values.size(); i++) {
        numerator += (x_values[i] - mean_x) * (y_values[i] - mean_y);
        denominator += (x_values[i] - mean_x) * (x_values[i] - mean_x);
    }

    double slope = (denominator != 0.0) ? numerator / denominator : 0.0;
    double intercept = mean_y - slope * mean_x;

    return {slope, intercept};
}

double EnhancedAutomaticSwitchoverLogic::calculateHealthScore(int channel_id) const {
    auto assessment = getPredictiveHealthAssessment(channel_id);

    double score = 0.0;

    // Current health component
    score += assessment.current_health * HEALTH_WEIGHT;

    // Future health component
    double future_health_avg = (assessment.predicted_health_30s +
                               assessment.predicted_health_60s +
                               assessment.predicted_health_5min) / 3.0;
    score += future_health_avg * TREND_WEIGHT;

    // Performance component
    auto history_it = health_history_.find(channel_id);
    if (history_it != health_history_.end() && !history_it->second.empty()) {
        const auto& perf = history_it->second.back().performance;
        double perf_score = 100.0;

        // Deduct for poor performance
        if (perf.average_cycle_time > 20.0) perf_score -= 20.0;
        if (perf.cpu_utilization > 70.0) perf_score -= 20.0;
        if (perf.error_count > 0) perf_score -= 30.0;

        perf_score = std::max(0.0, perf_score);
        score += perf_score * PERFORMANCE_WEIGHT;
    } else {
        score += 100.0 * PERFORMANCE_WEIGHT;  // Default perfect performance
    }

    // Reliability component (based on failure probability)
    double reliability_score = 100.0 * (1.0 - assessment.failure_probability_1min);
    score += reliability_score * RELIABILITY_WEIGHT;

    return score;
}

// ChannelHealthPredictor implementation

void ChannelHealthPredictor::train(
    const std::vector<std::pair<HealthFeatures, double>>& training_data) {

    if (training_data.empty()) {
        return;
    }

    // Simple implementation: Initialize weights for a small neural network
    // Input layer: 7 features
    // Hidden layer: 5 neurons
    // Output layer: 1 value (predicted health)

    const int input_size = 7;
    const int hidden_size = 5;

    // Initialize weights with small random values
    input_weights_.resize(hidden_size, std::vector<double>(input_size, 0.1));
    hidden_bias_.resize(hidden_size, 0.0);
    output_weights_.resize(1, std::vector<double>(hidden_size, 0.1));
    output_bias_ = 0.0;

    // Simple training loop (would use backpropagation in real implementation)
    // For now, just set reasonable values based on feature importance

    // Feature weights (manually tuned for health prediction)
    input_weights_[0] = {0.5, -0.8, 0.3, -0.4, -0.6, -0.2, 0.1};  // Focus on health and derivative
    input_weights_[1] = {0.3, -0.5, 0.4, -0.3, -0.5, -0.3, 0.1};  // Performance focus
    input_weights_[2] = {0.4, -0.6, 0.2, -0.5, -0.4, -0.4, 0.2};  // Mismatch/error focus
    input_weights_[3] = {0.6, -0.7, 0.3, -0.2, -0.3, -0.1, 0.1};  // Overall health
    input_weights_[4] = {0.2, -0.4, 0.5, -0.3, -0.7, -0.5, 0.3};  // Environmental

    // Output weights (combine hidden layer outputs)
    output_weights_[0] = {0.4, 0.3, 0.3, 0.5, 0.2};

    is_trained_ = true;
    prediction_confidence_ = 0.8;  // Fixed confidence for simple model
}

double ChannelHealthPredictor::predict(
    const HealthFeatures& features, double time_horizon) const {

    if (!is_trained_) {
        return features.current_health;  // No prediction without training
    }

    // Normalize features
    std::vector<double> normalized_features = {
        features.current_health / 100.0,
        (features.health_derivative + 10.0) / 20.0,  // Normalize to [0,1]
        features.performance_score,
        features.mismatch_rate,
        features.error_rate,
        features.environmental_stress,
        std::min(1.0, features.operational_hours / 1000.0)
    };

    // Forward pass through network
    std::vector<double> hidden_outputs(hidden_bias_.size());

    // Hidden layer
    for (size_t i = 0; i < hidden_outputs.size(); i++) {
        double sum = hidden_bias_[i];
        for (size_t j = 0; j < normalized_features.size(); j++) {
            sum += input_weights_[i][j] * normalized_features[j];
        }
        hidden_outputs[i] = activate(sum);
    }

    // Output layer
    double output = output_bias_;
    for (size_t i = 0; i < hidden_outputs.size(); i++) {
        output += output_weights_[0][i] * hidden_outputs[i];
    }

    // Apply time horizon decay
    double decay_factor = std::exp(-time_horizon / 300.0);  // 5-minute time constant
    double predicted_health = features.current_health * decay_factor +
                             (output * 100.0) * (1.0 - decay_factor);

    return std::max(0.0, std::min(100.0, predicted_health));
}

} // namespace ap