#ifndef PILOT_OVERRIDE_MANAGER_H
#define PILOT_OVERRIDE_MANAGER_H

#include "ap_types.h"
#include "pilot_input_sample.h"
#include "aircraft_configuration.h"
#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>
#include <functional>

namespace ap {

/**
 * @brief Pilot override detection method enumeration
 */
enum class OverrideDetectionMethod {
    CONTROL_FORCE,           // Control force/displacement threshold
    CONTROL_RATE,           // Rate of control input change
    DISCONNECT_SWITCH,      // Physical disconnect switch
    TRIM_WHEEL,            // Trim wheel movement
    MULTIPLE_INPUTS,       // Multiple simultaneous control inputs
    FLIGHT_PHASE_ADAPTIVE  // Phase-adaptive thresholds
};

/**
 * @brief Pilot override detection configuration
 */
struct OverrideDetectionConfig {
    // Force/displacement thresholds by flight phase
    std::map<FlightPhase, double> elevator_force_thresholds;
    std::map<FlightPhase, double> aileron_force_thresholds;
    std::map<FlightPhase, double> rudder_force_thresholds;
    
    // Rate thresholds (change per second)
    double elevator_rate_threshold{0.5};
    double aileron_rate_threshold{0.5};
    double rudder_rate_threshold{0.4};
    
    // Timing constraints
    std::chrono::milliseconds detection_timeout{100};
    std::chrono::milliseconds confirmation_time{50};
    std::chrono::milliseconds hysteresis_time{200};
    
    // Multi-input detection
    bool require_multiple_axes{false};
    double simultaneous_input_window_ms{100.0};
    
    // Advanced features
    bool enable_predictive_detection{true};
    bool enable_tactile_feedback{true};
};

/**
 * @brief Override transition configuration for graceful handover
 */
struct OverrideTransitionConfig {
    // Transition timing
    std::chrono::milliseconds fade_out_duration{500};
    std::chrono::milliseconds ramp_down_duration{300};
    std::chrono::milliseconds hysteresis_duration{2000};
    
    // Transition behavior
    bool enable_smooth_handover{true};
    bool preserve_trim_state{true};
    bool enable_command_blending{true};
    
    // Recovery behavior
    bool auto_resume_capability{false};
    std::chrono::milliseconds min_manual_time{5000};
    
    // Safety limits during transition
    double max_attitude_deviation_deg{5.0};
    double max_control_rate_change{0.1};
};

/**
 * @brief Pilot override state information
 */
struct OverrideState {
    bool is_active;                                // Currently in override state
    bool is_confirmed;                             // Override confirmed (not transient)
    OverrideDetectionMethod detection_method;      // How override was detected
    std::chrono::steady_clock::time_point start_time;  // When override started
    std::chrono::steady_clock::time_point end_time;    // When override ended
    
    // Detection details
    bool force_threshold_exceeded;
    bool rate_threshold_exceeded;
    bool disconnect_switch_pressed;
    bool multiple_axes_active;
    
    // Transition state
    bool transition_in_progress;
    double transition_progress;                    // 0.0 = full AP, 1.0 = full manual
    std::chrono::steady_clock::time_point transition_start;
    
    // Performance metrics
    double detection_time_ms;                      // Time to detect override
    double transition_time_ms;                     // Time to complete transition
    bool timing_requirements_met;                  // Met DO-178C timing requirements
};

/**
 * @brief Pilot override event for logging and analysis
 */
struct OverrideEvent {
    std::chrono::steady_clock::time_point timestamp;
    OverrideDetectionMethod method;
    FlightPhase flight_phase;
    AutopilotMode active_mode;
    AircraftState aircraft_state_at_detection;
    ControlCommands pilot_inputs_at_detection;
    double detection_time_ms;
    double transition_time_ms;
    std::string reason;
};

/**
 * @brief Advanced Pilot Override Manager
 * 
 * Implements sophisticated pilot override detection and graceful transition logic
 * per DO-178C DAL B requirements. Provides multiple detection methods, smooth
 * handover between autopilot and manual control, and comprehensive metrics.
 * 
 * DO-178C DAL B Compliance Features:
 * - Multiple independent override detection methods
 * - <100ms detection and response time
 * - Graceful transition with <1s handover time
 * - Flight phase adaptive thresholds
 * - Comprehensive timing and performance metrics
 * - Thread-safe operations with real-time guarantees
 * 
 * Safety Features:
 * - Predictive override detection to anticipate pilot intentions
 * - Smooth command blending to prevent abrupt control changes
 * - Hysteresis to prevent oscillation between modes
 * - Extensive validation and boundary checking
 * - Emergency override mechanisms always available
 * 
 * DAL: B (hazardous failure condition)
 */
class PilotOverrideManager {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit PilotOverrideManager(const AircraftConfiguration& config);
    
    ~PilotOverrideManager();
    
    /**
     * @brief Initialize the pilot override manager
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Configure override detection parameters
     * @param detection_config Detection configuration
     * @param transition_config Transition configuration
     * @return Status code indicating success or failure
     */
    StatusCode configure(const OverrideDetectionConfig& detection_config,
                        const OverrideTransitionConfig& transition_config);
    
    /**
     * @brief Process pilot inputs for override detection
     * @param state Current aircraft state
     * @param pilot_input Pilot control inputs
     * @param current_phase Current flight phase
     * @param active_mode Currently active autopilot mode
     * @return Status code indicating success or failure
     */
    StatusCode processInputs(const AircraftState& state,
                           const ControlCommands& pilot_input,
                           FlightPhase current_phase,
                           AutopilotMode active_mode);

    StatusCode processInputSample(const AircraftState& state,
                                  const PilotInputSample& sample,
                                  FlightPhase current_phase,
                                  AutopilotMode active_mode);
    
    /**
     * @brief Check if pilot override is currently active
     * @return true if override is active, false otherwise
     */
    bool isOverrideActive() const;
    
    /**
     * @brief Check if override transition is in progress
     * @return true if transition is in progress, false otherwise
     */
    bool isTransitionInProgress() const;
    
    /**
     * @brief Get current override state
     * @return Current override state information
     */
    OverrideState getOverrideState() const;
    
    /**
     * @brief Get transition progress (0.0 = full AP, 1.0 = full manual)
     * @return Transition progress as percentage
     */
    double getTransitionProgress() const;
    
    /**
     * @brief Process graceful transition between autopilot and manual control
     * @param autopilot_commands Current autopilot commands
     * @param pilot_commands Current pilot commands
     * @return Blended control commands for smooth transition
     */
    ControlCommands processGracefulTransition(const ControlCommands& autopilot_commands,
                                            const ControlCommands& pilot_commands);
    
    /**
     * @brief Force immediate override (emergency disconnect)
     * @param reason Reason for forced override
     * @return Status code indicating success or failure
     */
    StatusCode forceOverride(const std::string& reason);
    void releaseDisconnectSwitch();
    
    /**
     * @brief Clear override state and prepare for autopilot re-engagement
     * @return Status code indicating success or failure
     */
    StatusCode clearOverride(const PilotInputSample* latest_sample = nullptr);
    
    /**
     * @brief Check if autopilot can be re-engaged after override
     * @return true if re-engagement is allowed, false otherwise
     */
    bool canReengageAutopilot(const PilotInputSample* latest_sample = nullptr) const;
    
    /**
     * @brief Get performance metrics for certification
     * @return Map of performance metrics
     */
    std::map<std::string, double> getPerformanceMetrics() const;
    
    /**
     * @brief Get historical override events for analysis
     * @return Vector of override events
     */
    std::vector<OverrideEvent> getOverrideHistory() const;
    
    /**
     * @brief Set callback for override state changes
     * @param callback Function to call when override state changes
     */
    void setOverrideStateCallback(std::function<void(const OverrideState&)> callback);

private:
    /**
     * @brief Detect override using force/displacement thresholds
     * @param pilot_input Pilot control inputs
     * @param flight_phase Current flight phase
     * @return true if override detected, false otherwise
     */
    bool detectForceOverride(const ControlCommands& pilot_input, FlightPhase flight_phase);
    
    /**
     * @brief Detect override using rate of change thresholds
     * @param pilot_input Current pilot control inputs
     * @return true if override detected, false otherwise
     */
    bool detectRateOverride(const ControlCommands& pilot_input);
    
    /**
     * @brief Detect override using multiple simultaneous inputs
     * @param pilot_input Pilot control inputs
     * @return true if override detected, false otherwise
     */
    bool detectMultipleInputOverride(const ControlCommands& pilot_input);
    
    /**
     * @brief Predictive override detection based on input patterns
     * @param pilot_input Current pilot inputs
     * @param state Current aircraft state
     * @return true if override is likely imminent, false otherwise
     */
    bool detectPredictiveOverride(const ControlCommands& pilot_input, const AircraftState& state);
    
    /**
     * @brief Validate override detection timing requirements
     * @param detection_start_time Time when detection process started
     * @return true if timing requirements met, false otherwise
     */
    bool validateDetectionTiming(const std::chrono::steady_clock::time_point& detection_start_time) const;
    
    /**
     * @brief Start graceful transition from autopilot to manual control
     * @param detection_method Method used to detect override
     * @param active_mode Mode supplying automatic control before the override
     * @return Status code indicating success or failure
     */
    StatusCode startGracefulTransition(OverrideDetectionMethod detection_method,
                                       AutopilotMode active_mode);
    void beginTransition(TimePoint now);
    
    /**
     * @brief Update transition progress and blend commands
     * @param autopilot_commands Current autopilot commands
     * @param pilot_commands Current pilot commands
     * @return Blended control commands
     */
    ControlCommands updateTransitionProgress(const ControlCommands& autopilot_commands,
                                           const ControlCommands& pilot_commands);
    
    void updateReleaseEvidence(const PilotInputSample& sample, TimePoint now, bool override_detected);
    bool canReengageAutopilotUnlocked(TimePoint now, const PilotInputSample* latest_sample) const;
    OverrideState transitionStateAtUnlocked(TimePoint now) const;
    void synchronizeTransitionStateUnlocked(TimePoint now);
    
    /**
     * @brief Update control input history for rate detection
     * @param pilot_input Current pilot inputs
     */
    void updateInputHistory(const PilotInputSample& pilot_input);
    
    /**
     * @brief Calculate rate of change for control inputs
     * @return Rate of change for each control axis
     */
    ControlCommands calculateInputRates() const;
    
    /**
     * @brief Record override event for analysis
     * @param method Detection method used
     * @param state Aircraft state at detection
     * @param inputs Pilot inputs at detection
     */
    void recordOverrideEvent(OverrideDetectionMethod method,
                           const AircraftState& state,
                           const ControlCommands& inputs);
    
    /**
     * @brief Update performance metrics
     */
    void updatePerformanceMetrics();
    
    /**
     * @brief Get adaptive threshold for current flight phase
     * @param base_threshold Base threshold value
     * @param flight_phase Current flight phase
     * @param threshold_map Phase-specific threshold map
     * @return Adaptive threshold value
     */
    double getAdaptiveThreshold(double base_threshold,
                              FlightPhase flight_phase,
                              const std::map<FlightPhase, double>& threshold_map) const;

    // Configuration
    AircraftConfiguration aircraft_config_;
    OverrideDetectionConfig detection_config_;
    OverrideTransitionConfig transition_config_;
    double transition_start_progress_{0.0};
    double transition_duration_ms_{0.0};
    
    // Override state
    std::atomic<bool> override_active_;
    OverrideState current_state_{};

    struct AxisRelease {
        bool required = false;
        TimePoint last_sample{};
        TimePoint neutral_since{};
    };
    std::array<AxisRelease, PilotInputSample::THROTTLE> release_axes_{};
    
    // Input history for rate detection
    static constexpr size_t INPUT_HISTORY_SIZE = 10;
    std::vector<PilotInputSample> input_history_;
    
    // Event history
    std::vector<OverrideEvent> override_events_;
    static constexpr size_t MAX_EVENT_HISTORY = 100;
    
    // Performance metrics
    mutable std::map<std::string, double> performance_metrics_;
    
    // Callback for state changes
    std::function<void(const OverrideState&)> state_change_callback_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Timing
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point detection_start_time_;
};

} // namespace ap

#endif // PILOT_OVERRIDE_MANAGER_H
