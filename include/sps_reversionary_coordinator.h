#ifndef SPS_REVERSIONARY_COORDINATOR_H
#define SPS_REVERSIONARY_COORDINATOR_H

#include "stall_protection.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include <memory>
#include <chrono>
#include <functional>

namespace ap {

/**
 * @brief SPS Reversionary behavior coordination state
 */
struct SPSReversionaryState {
    // Current stall protection level
    StallProtectionState sps_state;
    StallProtectionState previous_sps_state;

    // Autopilot coordination
    AutopilotMode original_autopilot_mode;
    AutopilotMode current_autopilot_mode;
    bool autopilot_override_active;

    // Control command blending
    double sps_elevator_command;
    double autopilot_elevator_command;
    double blended_elevator_command;
    double sps_blend_factor; // 0.0 = full autopilot, 1.0 = full SPS

    // Timing metrics
    std::chrono::steady_clock::time_point coordination_start;
    std::chrono::microseconds last_coordination_duration;
    bool timing_requirement_met;

    // Reversionary flags
    bool reversionary_mode_active;
    bool stick_pusher_override;
    bool pilot_intervention_detected;

    // Notification tracking
    size_t notifications_sent;
    size_t notifications_acknowledged;
};

/**
 * @brief SPS Reversionary behavior event
 */
struct SPSReversionaryEvent {
    std::chrono::steady_clock::time_point timestamp;
    StallProtectionState new_state;
    StallProtectionState old_state;
    std::string description;
    bool requires_autopilot_action;
    AutopilotMode recommended_mode;
};

/**
 * @brief SPS Reversionary Coordinator
 *
 * Enhances coordination between Stall Protection System and Autopilot
 * to ensure proper reversionary behavior during stall conditions.
 *
 * Key enhancements:
 * - Real-time notification of stall protection state changes
 * - Sophisticated control command blending
 * - Full reversionary mode implementation
 * - 200ms timing validation per DO-178C requirements
 * - Predictive coordination for seamless transitions
 *
 * DAL: A (catastrophic failure condition)
 */
class SPSReversionaryCoordinator {
public:
    /**
     * @brief Configuration for reversionary behavior
     */
    struct Configuration {
        // Timing constraints
        std::chrono::microseconds max_coordination_time;
        std::chrono::microseconds notification_timeout;

        // Blending parameters
        double shaker_blend_factor;
        double pusher_blend_factor;
        double approach_stall_blend;
        double blend_rate_limit;

        // Reversionary behavior
        bool enable_predictive_reversion;
        bool enable_smooth_transitions;
        bool allow_pilot_override;
        double pilot_force_threshold;

        // Mode recommendations
        bool enable_mode_recommendations;
        double min_speed_margin_for_complex_modes;

        Configuration()
            : max_coordination_time(200000)
            , notification_timeout(50000)
            , shaker_blend_factor(0.3)
            , pusher_blend_factor(0.9)
            , approach_stall_blend(0.1)
            , blend_rate_limit(2.0)
            , enable_predictive_reversion(true)
            , enable_smooth_transitions(true)
            , allow_pilot_override(true)
            , pilot_force_threshold(10.0)
            , enable_mode_recommendations(true)
            , min_speed_margin_for_complex_modes(15.0)
        {}
    };

    using AFDNotificationCallback = std::function<void(const SPSReversionaryEvent&)>;
    using PilotAlertCallback = std::function<void(const std::string&)>;

    /**
     * @brief Constructor
     * @param sps Stall Protection System instance
     * @param afd Autopilot Flight Director instance
     * @param fcc Flight Control Computer instance
     * @param config Configuration
     */
    SPSReversionaryCoordinator(
        std::shared_ptr<StallProtectionSystem> sps,
        std::shared_ptr<AutopilotFlightDirector> afd,
        std::shared_ptr<FlightControlComputer> fcc,
        const Configuration& config = Configuration());

    /**
     * @brief Initialize the coordinator
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Process coordination cycle
     * @param state Current aircraft state
     * @param pilot_input Pilot control inputs
     * @return Status code
     */
    StatusCode coordinate(const AircraftState& state, const ControlCommands& pilot_input);

    /**
     * @brief Apply reversionary behavior to commands
     * @param autopilot_commands Commands from autopilot
     * @param sps_commands Commands from SPS
     * @param pilot_input Raw pilot inputs
     * @return Blended/coordinated commands
     */
    ControlCommands applyReversionaryBehavior(
        const ControlCommands& autopilot_commands,
        const ControlCommands& sps_commands,
        const ControlCommands& pilot_input);

    /**
     * @brief Register AFD notification callback
     * @param callback Function to call on SPS state changes
     */
    void registerAFDNotificationCallback(AFDNotificationCallback callback);

    /**
     * @brief Register pilot alert callback
     * @param callback Function to call for pilot alerts
     */
    void registerPilotAlertCallback(PilotAlertCallback callback);

    /**
     * @brief Get current reversionary state
     * @return Current state
     */
    SPSReversionaryState getCurrentState() const;

    /**
     * @brief Check if reversionary mode is active
     * @return true if active
     */
    bool isReversionaryModeActive() const;

    /**
     * @brief Get timing compliance status
     * @return true if meeting 200ms requirement
     */
    bool isTimingCompliant() const;

    /**
     * @brief Get coordination metrics
     * @return Map of metrics
     */
    std::map<std::string, double> getMetrics() const;

    /**
     * @brief Generate certification report
     * @return Report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Enable/disable coordinator
     * @param enabled true to enable
     */
    void setEnabled(bool enabled) { enabled_ = enabled; }

private:
    /**
     * @brief Process SPS state change
     * @param new_state New SPS state
     * @param old_state Previous SPS state
     */
    void processSPSStateChange(StallProtectionState new_state, StallProtectionState old_state);

    /**
     * @brief Notify autopilot of SPS state change
     * @param event Reversionary event
     * @return Status code
     */
    StatusCode notifyAutopilot(const SPSReversionaryEvent& event);

    /**
     * @brief Calculate command blend factor
     * @param sps_state Current SPS state
     * @param pilot_input Pilot inputs
     * @return Blend factor (0.0-1.0)
     */
    double calculateBlendFactor(StallProtectionState sps_state, const ControlCommands& pilot_input);

    /**
     * @brief Blend control commands
     * @param autopilot_cmd Autopilot command
     * @param sps_cmd SPS command
     * @param blend_factor Blending factor
     * @return Blended command
     */
    double blendCommands(double autopilot_cmd, double sps_cmd, double blend_factor);

    /**
     * @brief Detect pilot intervention
     * @param pilot_input Pilot control inputs
     * @return true if intervention detected
     */
    bool detectPilotIntervention(const ControlCommands& pilot_input);

    /**
     * @brief Recommend autopilot mode for current conditions
     * @param state Aircraft state
     * @param sps_state SPS state
     * @return Recommended mode
     */
    AutopilotMode recommendAutopilotMode(const AircraftState& state, StallProtectionState sps_state);

    /**
     * @brief Validate timing requirement
     * @param duration Coordination duration
     * @return true if within 200ms
     */
    bool validateTimingRequirement(std::chrono::microseconds duration);

    /**
     * @brief Update performance metrics
     */
    void updateMetrics();

    /**
     * @brief Apply smooth transition to blend factor
     * @param target_blend Target blend factor
     * @param current_blend Current blend factor
     * @param dt Time delta in seconds
     * @return Smoothed blend factor
     */
    double applySmoothTransition(double target_blend, double current_blend, double dt);

    // Components
    std::shared_ptr<StallProtectionSystem> sps_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<FlightControlComputer> fcc_;

    // Configuration
    Configuration config_;
    bool enabled_;

    // State
    SPSReversionaryState current_state_;
    std::chrono::steady_clock::time_point last_update_time_;

    // Callbacks
    std::vector<AFDNotificationCallback> afd_callbacks_;
    std::vector<PilotAlertCallback> pilot_callbacks_;

    // Performance metrics
    struct Metrics {
        size_t total_coordinations;
        size_t timing_violations;
        size_t state_transitions;
        size_t pilot_interventions;
        size_t autopilot_overrides;
        double average_coordination_time_us;
        double max_coordination_time_us;
        double average_blend_factor;
        size_t notification_failures;
        double timing_compliance_percentage;
    } metrics_;

    // Thread safety
    mutable std::mutex mutex_;

    // Timing measurement
    std::chrono::steady_clock::time_point coordination_start_time_;

    // Previous pilot input for intervention detection
    ControlCommands previous_pilot_input_;
    bool previous_input_valid_;
};

/**
 * @brief Factory function to create SPS Reversionary Coordinator
 */
std::unique_ptr<SPSReversionaryCoordinator> createSPSReversionaryCoordinator(
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<AutopilotFlightDirector> afd,
    std::shared_ptr<FlightControlComputer> fcc,
    const SPSReversionaryCoordinator::Configuration& config =
        SPSReversionaryCoordinator::Configuration{});

} // namespace ap

#endif // SPS_REVERSIONARY_COORDINATOR_H