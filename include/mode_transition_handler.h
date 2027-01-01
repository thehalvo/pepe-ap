#ifndef MODE_TRANSITION_HANDLER_H
#define MODE_TRANSITION_HANDLER_H

#include "ap_types.h"
#include "autopilot_flight_director.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <map>

namespace ap {

/**
 * @brief Mode transition limits for different mode pairs
 */
struct ModeTransitionLimits {
    double max_pitch_change_deg = 5.0;      // Maximum pitch change during transition (±5°)
    double max_bank_change_deg = 5.0;       // Maximum bank change during transition (±5°)
    double max_pitch_rate_deg_per_sec = 3.0; // Maximum pitch rate during transition
    double max_bank_rate_deg_per_sec = 5.0;  // Maximum bank rate during transition
    double transition_time_sec = 2.0;        // Target transition time
    bool smooth_transition_required = true;  // Whether smooth transition is required
};

/**
 * @brief Mode transition state tracking
 */
struct ModeTransitionState {
    bool in_transition = false;
    AutopilotMode from_mode = AutopilotMode::NONE;
    AutopilotMode to_mode = AutopilotMode::NONE;
    std::chrono::steady_clock::time_point start_time;
    Attitude initial_attitude;
    Attitude target_attitude;
    double progress = 0.0;  // 0.0 to 1.0
    bool limits_exceeded = false;
    double max_pitch_deviation_observed = 0.0;
    double max_bank_deviation_observed = 0.0;
    double max_pitch_rate_observed = 0.0;
    double max_bank_rate_observed = 0.0;
};

/**
 * @brief Control law blending state for smooth transitions
 */
struct ControlLawBlendingState {
    double blend_factor = 0.0;  // 0.0 = all from_mode, 1.0 = all to_mode
    ControlCommands from_mode_commands;
    ControlCommands to_mode_commands;
    ControlCommands blended_commands;
    bool blending_active = false;
};

/**
 * @brief Mode transition validation result
 */
struct TransitionValidationResult {
    bool valid = true;
    bool limits_exceeded = false;
    bool pitch_limit_ok = true;
    bool bank_limit_ok = true;
    bool pitch_rate_ok = true;
    bool bank_rate_ok = true;
    bool smoothness_ok = true;
    double pitch_deviation = 0.0;
    double bank_deviation = 0.0;
    double pitch_rate = 0.0;
    double bank_rate = 0.0;
    double smoothness_score = 1.0;  // 0.0 to 1.0, higher is smoother
    std::string validation_message;
};

/**
 * @brief Mode Transition Handler
 * 
 * Manages smooth transitions between autopilot modes with explicit
 * bank/pitch angle limits and control law handover validation.
 * 
 * Key features:
 * - Enforces ±5° attitude change limits during transitions
 * - Validates control law handover smoothness
 * - Provides control command blending for smooth transitions
 * - Tracks and reports transition metrics for certification
 * 
 * DAL: B (hazardous failure condition)
 */
class ModeTransitionHandler {
public:
    /**
     * @brief Constructor
     */
    ModeTransitionHandler();
    
    ~ModeTransitionHandler() = default;
    
    /**
     * @brief Initialize the transition handler
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Start a mode transition
     * @param from_mode Current autopilot mode
     * @param to_mode Target autopilot mode
     * @param current_attitude Current aircraft attitude
     * @return Status code indicating success or failure
     */
    StatusCode startTransition(
        AutopilotMode from_mode, AutopilotMode to_mode, const Attitude& current_attitude,
        std::chrono::milliseconds blend_budget = std::chrono::milliseconds::max());
    
    /**
     * @brief Update transition state
     * @param current_attitude Current aircraft attitude
     * @param dt Time step in seconds
     * @return Status code indicating success or failure
     */
    StatusCode updateTransition(const Attitude& current_attitude, double dt = 0.0);
    
    /**
     * @brief Complete the current transition
     * @return Status code indicating success or failure
     */
    StatusCode completeTransition();
    
    /**
     * @brief Abort the current transition
     * @param reason Reason for aborting
     * @return Status code indicating success or failure
     */
    StatusCode abortTransition(const std::string& reason);
    
    /**
     * @brief Check if a transition is currently in progress
     * @return true if transition is active, false otherwise
     */
    bool isTransitionActive() const;
    
    /**
     * @brief Get current transition state
     * @return Current transition state
     */
    ModeTransitionState getTransitionState() const;
    
    /**
     * @brief Validate transition limits
     * @param current_attitude Current aircraft attitude
     * @param dt Sample interval in seconds, or zero to use the monotonic clock
     * @return Validation result
     */
    TransitionValidationResult validateTransition(
        const Attitude& current_attitude, double dt = 0.0) const;
    
    /**
     * @brief Blend control commands for smooth transition
     * @param from_commands Commands from current mode
     * @param to_commands Commands from target mode
     * @param blend_factor Blending factor (0.0 to 1.0)
     * @return Blended control commands
     */
    ControlCommands blendControlCommands(const ControlCommands& from_commands,
                                        const ControlCommands& to_commands,
                                        double blend_factor) const;
    
    /**
     * @brief Get current control law blending state
     * @return Current blending state
     */
    ControlLawBlendingState getBlendingState() const;
    
    /**
     * @brief Update control law blending
     * @param from_commands Commands from current mode
     * @param to_commands Commands from target mode
     * @return Status code indicating success or failure
     */
    StatusCode updateBlending(const ControlCommands& from_commands,
                             const ControlCommands& to_commands);
    
    /**
     * @brief Configure transition limits for specific mode pair
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @param limits Transition limits
     * @return Status code indicating success or failure
     */
    StatusCode configureTransitionLimits(AutopilotMode from_mode,
                                        AutopilotMode to_mode,
                                        const ModeTransitionLimits& limits);
    
    /**
     * @brief Get transition limits for mode pair
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @return Transition limits
     */
    ModeTransitionLimits getTransitionLimits(AutopilotMode from_mode,
                                            AutopilotMode to_mode) const;
    
    /**
     * @brief Calculate target attitude for transition
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @param current_attitude Current attitude
     * @return Target attitude for smooth transition
     */
    Attitude calculateTargetAttitude(AutopilotMode from_mode,
                                    AutopilotMode to_mode,
                                    const Attitude& current_attitude) const;
    
    /**
     * @brief Get transition progress (0.0 to 1.0)
     * @return Current transition progress
     */
    double getTransitionProgress() const;
    
    /**
     * @brief Get transition metrics for certification
     * @return Map of transition metrics
     */
    std::map<std::string, double> getTransitionMetrics() const;
    
    /**
     * @brief Reset transition handler state
     */
    void reset();
    
    /**
     * @brief Check if mode transition requires smooth handover
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @return true if smooth transition is required
     */
    bool requiresSmoothTransition(AutopilotMode from_mode, AutopilotMode to_mode) const;
    
    /**
     * @brief Calculate smoothness score for control law handover
     * @param from_commands Previous control commands
     * @param to_commands New control commands
     * @param dt Time step
     * @return Smoothness score (0.0 to 1.0)
     */
    double calculateSmoothnessScore(const ControlCommands& from_commands,
                                   const ControlCommands& to_commands,
                                   double dt) const;

private:
    /**
     * @brief Initialize default transition limits
     */
    void initializeDefaultLimits();
    StatusCode completeTransitionUnlocked();
    ModeTransitionLimits getTransitionLimitsUnlocked(
        AutopilotMode from_mode,
        AutopilotMode to_mode) const;
    void resetUnlocked();
    TransitionValidationResult checkTransitionLimitsUnlocked(
        const Attitude& current_attitude,
        double dt) const;
    
    /**
     * @brief Calculate transition profile (S-curve)
     * @param elapsed_time Time since transition start
     * @param total_time Total transition time
     * @return Progress value (0.0 to 1.0) following S-curve
     */
    double calculateTransitionProfile(double elapsed_time, double total_time) const;
    
    /**
     * @brief Calculate attitude rate of change
     * @param current Current attitude
     * @param previous Previous attitude
     * @param dt Time step
     * @return Attitude rates (pitch, roll, yaw rates)
     */
    Attitude calculateAttitudeRates(const Attitude& current,
                                   const Attitude& previous,
                                   double dt) const;
    
    /**
     * @brief Apply rate limiting to attitude change
     * @param desired_attitude Desired attitude
     * @param current_attitude Current attitude
     * @param max_rates Maximum allowed rates
     * @param dt Time step
     * @return Rate-limited attitude
     */
    Attitude applyRateLimiting(const Attitude& desired_attitude,
                              const Attitude& current_attitude,
                              const Attitude& max_rates,
                              double dt) const;
    
    /**
     * @brief Generate transition key for mode pair
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @return Unique key string
     */
    std::string generateTransitionKey(AutopilotMode from_mode,
                                     AutopilotMode to_mode) const;
    
    // Transition state
    ModeTransitionState transition_state_;
    ControlLawBlendingState blending_state_;
    double blend_duration_sec_{0.0};
    
    // Previous attitude for rate calculation
    Attitude previous_attitude_;
    std::chrono::steady_clock::time_point previous_update_time_;
    
    // Transition limits configuration
    std::map<std::string, ModeTransitionLimits> transition_limits_;
    ModeTransitionLimits default_limits_;
    
    // Metrics tracking
    mutable std::map<std::string, double> transition_metrics_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // MODE_TRANSITION_HANDLER_H
