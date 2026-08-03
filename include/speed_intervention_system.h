#ifndef SPEED_INTERVENTION_SYSTEM_H
#define SPEED_INTERVENTION_SYSTEM_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "flight_envelope_protection.h"
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>
#include <functional>

namespace ap {

// Forward declarations
class FlightEnvelopeProtection;
class FlightControlComputer;
class FMSInterface;

/**
 * @brief Speed intervention modes for autopilot system
 * 
 * These modes provide different levels of speed control and intervention
 * DAL: A (catastrophic failure condition)
 */
enum class SpeedInterventionMode {
    INACTIVE,           // No speed intervention active
    SPEED_SELECT,       // Direct speed target selection by pilot
    SPEED_HOLD,         // Maintain current speed
    MANAGED_SPEED,      // FMS-managed speed profile following
    SPEED_PROTECTION    // Override mode for envelope protection
};

/**
 * @brief Speed target source for intervention system
 */
enum class SpeedTargetSource {
    PILOT_SELECTED,     // Speed set by pilot on MCP
    FMS_COMPUTED,       // Speed from FMS profile
    CURRENT_SPEED,      // Current aircraft speed (for hold)
    PROTECTION_LIMIT    // Speed limit from envelope protection
};

/**
 * @brief Speed intervention status
 */
struct SpeedInterventionStatus {
    SpeedInterventionMode active_mode;
    SpeedTargetSource target_source;
    Knots target_speed;
    Knots current_speed;
    Knots speed_error;
    double throttle_command;
    double pitch_command;
    bool protection_active;
    bool fms_override;
    std::chrono::steady_clock::time_point last_update;
};

/**
 * @brief Speed control parameters for tuning
 */
struct SpeedControlParameters {
    // PID gains for speed control
    double kp_throttle = 0.02;      // Proportional gain for throttle
    double ki_throttle = 0.005;     // Integral gain for throttle
    double kd_throttle = 0.01;      // Derivative gain for throttle
    
    double kp_pitch = 0.05;         // Proportional gain for pitch
    double ki_pitch = 0.002;        // Integral gain for pitch
    double kd_pitch = 0.02;         // Derivative gain for pitch
    
    // Control limits
    double max_throttle_rate = 0.1;  // Max throttle change per second
    double max_pitch_rate = 3.0;     // Max pitch rate deg/s
    double speed_tolerance = 2.0;    // Speed tolerance in knots
    
    // Energy management
    double energy_share_factor = 0.7; // 0=pitch only, 1=throttle only
    double altitude_priority = 0.8;   // Priority for altitude vs speed
};

/**
 * @brief Speed mode transition request
 */
struct SpeedModeTransitionRequest {
    SpeedInterventionMode from_mode;
    SpeedInterventionMode to_mode;
    SpeedTargetSource target_source;
    Knots target_speed;
    std::chrono::steady_clock::time_point request_time;
    bool pilot_initiated;
    std::string reason;
};

/**
 * @brief Speed intervention system interface
 * 
 * Provides speed control and intervention capabilities for the autopilot
 * Complies with DO-178C requirements for DAL A software
 */
class SpeedInterventionSystem {
public:
    virtual ~SpeedInterventionSystem() = default;
    
    /**
     * @brief Initialize the speed intervention system
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;
    
    /**
     * @brief Update speed intervention with current aircraft state
     * @param state Current aircraft state
     * @param dt Time delta since last update
     * @return Status code indicating success or failure
     */
    virtual StatusCode update(const AircraftState& state, double dt) = 0;
    
    /**
     * @brief Set the active speed intervention mode
     * @param mode Desired speed intervention mode
     * @param target_speed Target speed (if applicable)
     * @return Status code indicating success or failure
     */
    virtual StatusCode setMode(SpeedInterventionMode mode, Knots target_speed = 0.0) = 0;
    
    /**
     * @brief Get the current speed intervention mode
     * @return Current active mode
     */
    virtual SpeedInterventionMode getMode() const = 0;
    
    /**
     * @brief Get the current speed intervention status
     * @return Current status structure
     */
    virtual SpeedInterventionStatus getStatus() const = 0;
    
    /**
     * @brief Get control commands from speed intervention
     * @return Control commands for throttle and pitch
     */
    virtual ControlCommands getControlCommands() const = 0;
    
    /**
     * @brief Set FMS speed target for managed mode
     * @param fms_speed FMS computed speed target
     * @return Status code indicating success or failure
     */
    virtual StatusCode setFMSSpeed(Knots fms_speed) = 0;
    
    /**
     * @brief Enable or disable speed intervention
     * @param enabled true to enable, false to disable
     */
    virtual void setEnabled(bool enabled) = 0;
    
    /**
     * @brief Check if speed intervention is enabled
     * @return true if enabled, false otherwise
     */
    virtual bool isEnabled() const = 0;
    
    /**
     * @brief Set speed control parameters for tuning
     * @param params Control parameters structure
     * @return Status code indicating success or failure
     */
    virtual StatusCode setControlParameters(const SpeedControlParameters& params) = 0;
    
    /**
     * @brief Register callback for mode transitions
     * @param callback Function to call on mode changes
     * @return Status code indicating success or failure
     */
    virtual StatusCode registerModeChangeCallback(
        std::function<void(const SpeedModeTransitionRequest&)> callback) = 0;
};

/**
 * @brief Standard implementation of speed intervention system
 * 
 * Implements speed control and intervention with envelope protection coordination
 * DAL: A (catastrophic failure condition)
 */
class StandardSpeedInterventionSystem : public SpeedInterventionSystem {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     * @param fep Flight envelope protection system
     * @param fms FMS interface for managed speed
     */
    StandardSpeedInterventionSystem(
        const AircraftConfiguration& config,
        FlightEnvelopeProtection* fep,
        FMSInterface* fms = nullptr);
    
    ~StandardSpeedInterventionSystem() override = default;
    
    // SpeedInterventionSystem interface implementation
    StatusCode initialize() override;
    StatusCode update(const AircraftState& state, double dt) override;
    StatusCode setMode(SpeedInterventionMode mode, Knots target_speed = 0.0) override;
    SpeedInterventionMode getMode() const override;
    SpeedInterventionStatus getStatus() const override;
    ControlCommands getControlCommands() const override;
    StatusCode setFMSSpeed(Knots fms_speed) override;
    void setEnabled(bool enabled) override;
    bool isEnabled() const override;
    StatusCode setControlParameters(const SpeedControlParameters& params) override;
    StatusCode registerModeChangeCallback(
        std::function<void(const SpeedModeTransitionRequest&)> callback) override;

private:
    /**
     * @brief Validate mode transition request
     * @param from_mode Current mode
     * @param to_mode Requested mode
     * @param state Current aircraft state
     * @return true if transition is valid
     */
    bool validateModeTransition(SpeedInterventionMode from_mode, 
                               SpeedInterventionMode to_mode,
                               const AircraftState& state) const;
    
    /**
     * @brief Execute mode transition
     * @param request Transition request
     * @return Status code indicating success or failure
     */
    StatusCode executeModeTransition(const SpeedModeTransitionRequest& request);
    
    /**
     * @brief Update speed select mode
     * @param state Current aircraft state
     * @param dt Time delta
     */
    void updateSpeedSelectMode(const AircraftState& state, double dt);
    
    /**
     * @brief Update speed hold mode
     * @param state Current aircraft state
     * @param dt Time delta
     */
    void updateSpeedHoldMode(const AircraftState& state, double dt);
    
    /**
     * @brief Update managed speed mode
     * @param state Current aircraft state
     * @param dt Time delta
     */
    void updateManagedSpeedMode(const AircraftState& state, double dt);
    
    /**
     * @brief Update speed protection mode
     * @param state Current aircraft state
     * @param dt Time delta
     */
    void updateSpeedProtectionMode(const AircraftState& state, double dt);
    
    /**
     * @brief Compute control commands for speed tracking
     * @param speed_error Speed error in knots
     * @param state Current aircraft state
     * @param dt Time delta
     * @return Control commands
     */
    ControlCommands computeSpeedControl(Knots speed_error, 
                                       const AircraftState& state, 
                                       double dt);
    
    /**
     * @brief Apply rate limiting to control commands
     * @param commands Raw control commands
     * @param dt Time delta
     * @return Rate-limited commands
     */
    ControlCommands applyRateLimiting(const ControlCommands& commands, double dt);
    
    /**
     * @brief Coordinate with envelope protection
     * @param commands Computed control commands
     * @param state Current aircraft state
     * @return Coordinated commands
     */
    ControlCommands coordinateWithEnvelopeProtection(const ControlCommands& commands,
                                                    const AircraftState& state);
    
    /**
     * @brief Check for protection override conditions
     * @param state Current aircraft state
     * @return true if protection should override
     */
    bool checkProtectionOverride(const AircraftState& state) const;
    
    /**
     * @brief Reset control integrators
     */
    void resetIntegrators();
    
    /**
     * @brief Update performance metrics for certification
     */
    void updatePerformanceMetrics(const AircraftState& state);
    
    // Member variables
    AircraftConfiguration aircraft_config_;
    FlightEnvelopeProtection* fep_;
    FMSInterface* fms_;
    
    // State variables
    bool enabled_;
    SpeedInterventionMode current_mode_;
    SpeedTargetSource target_source_;
    Knots target_speed_;
    Knots fms_speed_;
    Knots current_speed_;
    bool capture_hold_speed_;
    
    // Control state
    ControlCommands current_commands_;
    double throttle_integrator_;
    double pitch_integrator_;
    Knots last_speed_error_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Control parameters
    SpeedControlParameters control_params_;
    
    // Mode transition callbacks
    std::vector<std::function<void(const SpeedModeTransitionRequest&)>> mode_callbacks_;
    
    // Performance metrics
    std::atomic<size_t> total_updates_;
    std::atomic<size_t> mode_transitions_;
    std::atomic<size_t> protection_activations_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Factory function to create speed intervention system
 * @param config Aircraft configuration
 * @param fep Flight envelope protection system
 * @param fms FMS interface
 * @return Unique pointer to speed intervention system
 */
std::unique_ptr<SpeedInterventionSystem> createSpeedInterventionSystem(
    const AircraftConfiguration& config,
    FlightEnvelopeProtection* fep,
    FMSInterface* fms = nullptr);

} // namespace ap

#endif // SPEED_INTERVENTION_SYSTEM_H
