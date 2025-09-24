#ifndef ENHANCED_AUTOMATIC_SWITCHOVER_LOGIC_H
#define ENHANCED_AUTOMATIC_SWITCHOVER_LOGIC_H

#include "ap_types.h"
#include "automatic_channel_switching.h"
#include "input_data_mismatch_detector.h"
#include <memory>
#include <vector>
#include <chrono>
#include <deque>
#include <unordered_map>
#include <mutex>
#include <atomic>

namespace ap {

/**
 * @brief Health trend indicators
 */
enum class HealthTrend {
    IMPROVING,      // Health metrics improving
    STABLE,         // Health metrics stable
    DEGRADING,      // Health metrics degrading
    CRITICAL        // Rapid degradation
};

/**
 * @brief Predictive health assessment
 */
struct PredictiveHealthAssessment {
    int channel_id;
    double current_health;
    double predicted_health_30s;
    double predicted_health_60s;
    double predicted_health_5min;
    HealthTrend trend;
    double failure_probability_1min;
    double time_to_failure_estimate;  // seconds, -1 if not failing
    std::vector<std::string> degradation_indicators;
    std::chrono::steady_clock::time_point assessment_time;
};

/**
 * @brief Switchover decision factors
 */
struct SwitchoverDecisionFactors {
    double health_factor;         // 0.0 to 1.0
    double mismatch_factor;       // 0.0 to 1.0
    double performance_factor;    // 0.0 to 1.0
    double reliability_factor;    // 0.0 to 1.0
    double environmental_factor;  // 0.0 to 1.0

    double getOverallScore() const {
        return (health_factor + mismatch_factor + performance_factor +
                reliability_factor + environmental_factor) / 5.0;
    }
};

/**
 * @brief Switchover prediction
 */
struct SwitchoverPrediction {
    bool switchover_recommended;
    int recommended_primary_channel;
    int recommended_backup_channel;
    SwitchUrgency urgency;
    double confidence;  // 0.0 to 1.0
    std::chrono::seconds time_until_switchover;
    std::string primary_reason;
    SwitchoverDecisionFactors decision_factors;
};

/**
 * @brief Channel performance metrics
 */
struct ChannelPerformanceMetrics {
    Milliseconds average_cycle_time;
    Milliseconds worst_cycle_time;
    double cpu_utilization;
    double memory_usage;
    uint64_t error_count;
    uint64_t warning_count;
    double command_accuracy;  // Compared to voted output
    std::chrono::steady_clock::time_point last_update;
};

/**
 * @brief Historical health data point
 */
struct HealthDataPoint {
    double health_percentage;
    ChannelPerformanceMetrics performance;
    int mismatch_count;
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Enhanced automatic switchover configuration
 */
struct EnhancedSwitchoverConfig {
    // Predictive health thresholds
    double critical_health_threshold = 40.0;    // Immediate switch
    double warning_health_threshold = 60.0;     // Plan switch
    double minimum_health_differential = 20.0;  // Min difference to switch

    // Prediction parameters
    Milliseconds prediction_window = 5000.0;    // 5 second window
    int min_data_points_for_prediction = 10;
    double trend_significance_threshold = 0.1;

    // Switchover constraints
    Milliseconds min_time_between_switches = 10000.0;  // 10 seconds
    Milliseconds max_switchover_time = 100.0;          // 100ms requirement
    int max_switches_per_hour = 10;

    // Environmental adaptation
    bool enable_environmental_adaptation = true;
    bool enable_flight_phase_adaptation = true;
};

/**
 * @brief Enhanced automatic switchover logic with predictive health monitoring
 *
 * Implements advanced channel switchover logic that uses machine learning-inspired
 * predictive analytics to anticipate channel failures before they occur, enabling
 * proactive switching to maintain system reliability.
 *
 * Features:
 * - Real-time health trend analysis
 * - Predictive failure detection
 * - Multi-factor decision making
 * - Environmental and flight phase adaptation
 * - Switchover impact prediction
 * - Historical performance tracking
 *
 * Requirements addressed:
 * - FCC-1.3.3: Automatic switchover within 100ms
 * - FCC-1.3.4: Predictive health monitoring
 * - FCC-1.3.5: Minimize transient disruptions
 *
 * DAL: A (safety-critical)
 */
class EnhancedAutomaticSwitchoverLogic {
public:
    /**
     * @brief Constructor
     * @param config Enhanced switchover configuration
     */
    explicit EnhancedAutomaticSwitchoverLogic(const EnhancedSwitchoverConfig& config);

    ~EnhancedAutomaticSwitchoverLogic() = default;

    /**
     * @brief Initialize the enhanced switchover logic
     * @param num_channels Number of channels in the system
     * @return Status code
     */
    StatusCode initialize(int num_channels);

    /**
     * @brief Update channel health data
     * @param channel_id Channel ID
     * @param health_percentage Current health percentage
     * @param performance Current performance metrics
     * @param mismatch_count Recent mismatch count
     */
    void updateChannelHealth(int channel_id,
                           double health_percentage,
                           const ChannelPerformanceMetrics& performance,
                           int mismatch_count);

    /**
     * @brief Get predictive health assessment for a channel
     * @param channel_id Channel ID
     * @return Predictive health assessment
     */
    PredictiveHealthAssessment getPredictiveHealthAssessment(int channel_id) const;

    /**
     * @brief Predict if switchover will be needed
     * @param current_primary Primary channel ID
     * @param current_backup Backup channel ID
     * @param environmental_conditions Current conditions
     * @return Switchover prediction
     */
    SwitchoverPrediction predictSwitchoverNeed(
        int current_primary,
        int current_backup,
        const EnvironmentalConditions& environmental_conditions);

    /**
     * @brief Evaluate switchover decision
     * @param channel_info Current channel information
     * @param mismatch_info Recent mismatches
     * @param environmental_conditions Environmental conditions
     * @return Enhanced switch decision
     */
    ChannelSwitchDecision evaluateSwitchoverDecision(
        const std::vector<ChannelHealthInfo>& channel_info,
        const std::vector<InputDataMismatch>& mismatch_info,
        const EnvironmentalConditions& environmental_conditions);

    /**
     * @brief Record switchover event
     * @param event Switchover event details
     */
    void recordSwitchoverEvent(const ChannelSwitchEvent& event);

    /**
     * @brief Get switchover recommendations
     * @return Vector of channel IDs in order of preference
     */
    std::vector<int> getSwitchoverRecommendations() const;

    /**
     * @brief Check if switchover is safe at current time
     * @param from_channel Source channel
     * @param to_channel Target channel
     * @return true if switchover is safe
     */
    bool isSwitchoverSafe(int from_channel, int to_channel) const;

    /**
     * @brief Get historical switchover success rate
     * @return Success rate (0.0 to 1.0)
     */
    double getSwitchoverSuccessRate() const;

    /**
     * @brief Enable/disable predictive health monitoring
     * @param enabled true to enable
     */
    void setPredictiveMonitoringEnabled(bool enabled) {
        predictive_monitoring_enabled_ = enabled;
    }

    /**
     * @brief Update flight phase for adaptation
     * @param phase Current flight phase
     */
    void updateFlightPhase(FlightPhase phase) {
        current_flight_phase_ = phase;
    }

private:
    /**
     * @brief Analyze health trend for a channel
     * @param channel_id Channel ID
     * @return Health trend
     */
    HealthTrend analyzeHealthTrend(int channel_id) const;

    /**
     * @brief Predict future health using regression
     * @param channel_id Channel ID
     * @param prediction_horizon Time horizon in seconds
     * @return Predicted health percentage
     */
    double predictFutureHealth(int channel_id, double prediction_horizon) const;

    /**
     * @brief Calculate failure probability
     * @param channel_id Channel ID
     * @param time_horizon Time horizon in seconds
     * @return Failure probability (0.0 to 1.0)
     */
    double calculateFailureProbability(int channel_id, double time_horizon) const;

    /**
     * @brief Evaluate switchover impact
     * @param from_channel Source channel
     * @param to_channel Target channel
     * @return Impact score (0.0 = no impact, 1.0 = high impact)
     */
    double evaluateSwitchoverImpact(int from_channel, int to_channel) const;

    /**
     * @brief Apply environmental adaptation
     * @param base_factors Base decision factors
     * @param conditions Environmental conditions
     * @return Adapted decision factors
     */
    SwitchoverDecisionFactors applyEnvironmentalAdaptation(
        const SwitchoverDecisionFactors& base_factors,
        const EnvironmentalConditions& conditions) const;

    /**
     * @brief Apply flight phase adaptation
     * @param base_factors Base decision factors
     * @param phase Flight phase
     * @return Adapted decision factors
     */
    SwitchoverDecisionFactors applyFlightPhaseAdaptation(
        const SwitchoverDecisionFactors& base_factors,
        FlightPhase phase) const;

    /**
     * @brief Check switchover rate limits
     * @return true if within rate limits
     */
    bool checkSwitchoverRateLimits() const;

    /**
     * @brief Update channel rankings based on current data
     */
    void updateChannelRankings();

    /**
     * @brief Perform linear regression on health data
     * @param data_points Health data points
     * @return Pair of (slope, intercept)
     */
    std::pair<double, double> performLinearRegression(
        const std::deque<HealthDataPoint>& data_points) const;

    /**
     * @brief Calculate health score for ranking
     * @param channel_id Channel ID
     * @return Health score
     */
    double calculateHealthScore(int channel_id) const;

    // Configuration
    EnhancedSwitchoverConfig config_;
    int num_channels_;

    // Current state
    std::atomic<bool> predictive_monitoring_enabled_;
    std::atomic<FlightPhase> current_flight_phase_;

    // Health tracking
    mutable std::mutex health_mutex_;
    std::unordered_map<int, std::deque<HealthDataPoint>> health_history_;
    std::unordered_map<int, PredictiveHealthAssessment> latest_assessments_;

    // Channel rankings
    std::vector<int> channel_rankings_;  // Best to worst
    std::chrono::steady_clock::time_point last_ranking_update_;

    // Switchover history
    std::deque<ChannelSwitchEvent> switchover_history_;
    std::chrono::steady_clock::time_point last_switchover_time_;

    // Performance tracking
    uint64_t total_switchovers_ = 0;
    uint64_t successful_switchovers_ = 0;
    uint64_t predictive_switchovers_ = 0;
    uint64_t emergency_switchovers_ = 0;

    // Constants
    static constexpr size_t MAX_HEALTH_HISTORY_SIZE = 100;
    static constexpr size_t MAX_SWITCHOVER_HISTORY = 50;
    static constexpr double HEALTH_WEIGHT = 0.4;
    static constexpr double PERFORMANCE_WEIGHT = 0.3;
    static constexpr double RELIABILITY_WEIGHT = 0.2;
    static constexpr double TREND_WEIGHT = 0.1;
};

/**
 * @brief Machine learning-inspired health predictor
 *
 * Uses simple ML techniques for health prediction without
 * requiring external ML libraries.
 */
class ChannelHealthPredictor {
public:
    /**
     * @brief Feature vector for health prediction
     */
    struct HealthFeatures {
        double current_health;
        double health_derivative;      // Rate of change
        double performance_score;
        double mismatch_rate;
        double error_rate;
        double environmental_stress;   // 0.0 to 1.0
        double operational_hours;
    };

    /**
     * @brief Train the predictor with historical data
     * @param training_data Historical health data with outcomes
     */
    void train(const std::vector<std::pair<HealthFeatures, double>>& training_data);

    /**
     * @brief Predict future health
     * @param features Current health features
     * @param time_horizon Prediction horizon in seconds
     * @return Predicted health percentage
     */
    double predict(const HealthFeatures& features, double time_horizon) const;

    /**
     * @brief Get prediction confidence
     * @return Confidence score (0.0 to 1.0)
     */
    double getPredictionConfidence() const { return prediction_confidence_; }

private:
    // Simple neural network weights (single hidden layer)
    std::vector<std::vector<double>> input_weights_;
    std::vector<double> hidden_bias_;
    std::vector<std::vector<double>> output_weights_;
    double output_bias_;

    // Model parameters
    double prediction_confidence_ = 0.0;
    bool is_trained_ = false;

    // Activation function (sigmoid)
    double activate(double x) const {
        return 1.0 / (1.0 + std::exp(-x));
    }
};

} // namespace ap

#endif // ENHANCED_AUTOMATIC_SWITCHOVER_LOGIC_H