#ifndef FEP_INTERVENTION_LOGIC_H
#define FEP_INTERVENTION_LOGIC_H

#include "ap_types.h"
#include "flight_envelope_protection.h"
#include <chrono>
#include <vector>
#include <memory>
#include <unordered_map>

namespace ap {

/**
 * @brief Intervention levels for graduated FEP response
 */
enum class InterventionLevel {
    NONE = 0,           // No intervention
    ADVISORY = 1,       // Visual/aural warnings only
    SOFT_LIMIT = 2,     // Soft control limiting (pilot can override)
    HARD_LIMIT = 3,     // Hard control limiting (reduced override authority)
    FULL_OVERRIDE = 4   // Full FEP override (minimal pilot authority)
};

/**
 * @brief Intervention strategy for a specific limit
 */
struct InterventionStrategy {
    LimitType limit_type;
    InterventionLevel current_level;
    InterventionLevel target_level;
    double transition_progress;  // 0.0 to 1.0
    std::chrono::steady_clock::time_point transition_start;
    std::chrono::milliseconds transition_duration;
    double intervention_authority;  // 0.0 to 1.0
    bool predictive_enabled;
    double prediction_horizon_sec;
};

/**
 * @brief Multi-axis intervention coordination data
 */
struct MultiAxisCoordination {
    std::vector<LimitType> active_limits;
    std::unordered_map<LimitType, double> limit_priorities;
    std::unordered_map<LimitType, double> intervention_weights;
    bool conflict_detected;
    std::string conflict_resolution_strategy;
};

/**
 * @brief FEP intervention command modification
 */
struct InterventionCommand {
    ControlCommands original;
    ControlCommands modified;
    std::vector<LimitType> limits_enforced;
    std::vector<LimitType> limits_applied;
    InterventionLevel max_intervention_level;
    double total_intervention_authority;
    std::chrono::microseconds processing_time;
};

/**
 * @brief Enhanced FEP Intervention Logic Manager
 *
 * Provides complete intervention logic for all limit types with
 * graduated response, predictive capabilities, and multi-axis coordination
 *
 * DAL: A (catastrophic failure condition)
 */
class FEPInterventionLogic {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit FEPInterventionLogic(const AircraftConfiguration& config);

    ~FEPInterventionLogic() = default;

    /**
     * @brief Initialize the intervention logic system
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Update intervention strategies based on current state
     * @param state Current aircraft state
     * @param limits Current envelope limits
     * @return Status code
     */
    StatusCode updateStrategies(const AircraftState& state,
                               const std::vector<EnvelopeLimit>& limits);

    /**
     * @brief Apply intervention logic to control commands
     * @param commands Original control commands
     * @param state Current aircraft state
     * @param limits Current envelope limits
     * @return Intervention command result
     */
    InterventionCommand applyIntervention(const ControlCommands& commands,
                                        const AircraftState& state,
                                        const std::vector<EnvelopeLimit>& limits);

    /**
     * @brief Get current intervention strategy for a limit
     * @param type Limit type
     * @return Current intervention strategy
     */
    InterventionStrategy getStrategy(LimitType type) const;

    /**
     * @brief Set intervention parameters for a limit type
     * @param type Limit type
     * @param soft_threshold Threshold for soft intervention (% of limit)
     * @param hard_threshold Threshold for hard intervention (% of limit)
     * @param transition_time_ms Transition time between levels
     */
    void setInterventionParameters(LimitType type,
                                 double soft_threshold,
                                 double hard_threshold,
                                 std::chrono::milliseconds transition_time_ms);

    /**
     * @brief Enable/disable predictive intervention
     * @param type Limit type
     * @param enabled Enable predictive intervention
     * @param horizon_sec Prediction horizon in seconds
     */
    void setPredictiveIntervention(LimitType type, bool enabled, double horizon_sec);

    /**
     * @brief Get multi-axis coordination status
     * @return Current coordination data
     */
    MultiAxisCoordination getCoordinationStatus() const;

    /**
     * @brief Check if intervention timing meets DO-178C requirements
     * @return True if within 200ms requirement
     */
    bool meetsTimingRequirement() const;

    /**
     * @brief Get intervention statistics for certification
     * @return Pair of (timing_violations, total_interventions)
     */
    std::pair<size_t, size_t> getInterventionStats() const;

private:
    /**
     * @brief Calculate appropriate intervention level
     * @param limit Current limit status
     * @param state Aircraft state
     * @return Calculated intervention level
     */
    InterventionLevel calculateInterventionLevel(const EnvelopeLimit& limit,
                                               const AircraftState& state);

    /**
     * @brief Apply graduated control limiting
     * @param commands Commands to modify
     * @param strategy Intervention strategy
     * @param limit Envelope limit
     * @param state Aircraft state
     */
    void applyGraduatedLimiting(ControlCommands& commands,
                               const InterventionStrategy& strategy,
                               const EnvelopeLimit& limit,
                               const AircraftState& state);

    /**
     * @brief Apply predictive intervention
     * @param commands Commands to modify
     * @param strategy Intervention strategy
     * @param limit Envelope limit
     * @param state Aircraft state
     */
    void applyPredictiveIntervention(ControlCommands& commands,
                                   const InterventionStrategy& strategy,
                                   const EnvelopeLimit& limit,
                                   const AircraftState& state);

    /**
     * @brief Coordinate multi-axis interventions
     * @param commands Commands to modify
     * @param active_strategies Active intervention strategies
     * @param state Aircraft state
     */
    void coordinateMultiAxisIntervention(ControlCommands& commands,
                                       const std::vector<InterventionStrategy>& active_strategies,
                                       const AircraftState& state);

    /**
     * @brief Update strategy transition
     * @param strategy Strategy to update
     * @param target_level Target intervention level
     */
    void updateStrategyTransition(InterventionStrategy& strategy,
                                InterventionLevel target_level);

    /**
     * @brief Calculate control authority based on intervention level
     * @param level Intervention level
     * @param transition_progress Transition progress (0-1)
     * @return Control authority (0-1)
     */
    double calculateControlAuthority(InterventionLevel level,
                                   double transition_progress) const;

    /**
     * @brief Predict future state for intervention
     * @param state Current state
     * @param horizon_sec Prediction horizon
     * @param limit_type Limit type to predict
     * @return Predicted value
     */
    double predictFutureValue(const AircraftState& state,
                            double horizon_sec,
                            LimitType limit_type) const;

    /**
     * @brief Apply control smoothing for passenger comfort
     * @param original Original command
     * @param target Target command
     * @param rate_limit Maximum rate of change
     * @param dt Time step
     * @return Smoothed command
     */
    double applySmoothingFilter(double original, double target,
                               double rate_limit, double dt) const;

    // Configuration
    AircraftConfiguration config_;

    // Intervention strategies for each limit type
    std::unordered_map<LimitType, InterventionStrategy> strategies_;

    // Multi-axis coordination
    MultiAxisCoordination coordination_;

    // Timing tracking for DO-178C compliance
    mutable std::chrono::steady_clock::time_point last_intervention_time_;
    mutable std::atomic<size_t> timing_violations_{0};
    mutable std::atomic<size_t> total_interventions_{0};

    // Control smoothing parameters
    std::unordered_map<LimitType, double> control_rate_limits_;

    // Previous commands for rate limiting
    ControlCommands previous_commands_;
    std::chrono::steady_clock::time_point previous_time_;
};

} // namespace ap

#endif // FEP_INTERVENTION_LOGIC_H
