#ifndef COUPLED_GO_AROUND_AUTOPILOT_INTEGRATION_H
#define COUPLED_GO_AROUND_AUTOPILOT_INTEGRATION_H

#include "ap_types.h"
#include "autopilot_flight_director.h"
#include "coupled_go_around_system.h"
#include "flight_control_computer.h"
#include "fadec_interface.h"
#include "mode_transition_handler.h"
#include <memory>
#include <mutex>

namespace ap {

/**
 * @brief Integration states for coupled go-around
 */
enum class GoAroundIntegrationState {
    STANDBY,                    // System ready but not active
    ARMING,                     // Preparing for go-around activation
    ACTIVE,                     // Go-around active and controlling
    MONITORING,                 // Monitoring for completion
    TRANSITIONING,              // Transitioning to next mode
    DISENGAGED                  // System disengaged
};

/**
 * @brief Coupled Go-Around Autopilot Integration
 * 
 * Provides seamless integration between the coupled go-around system,
 * autopilot flight director, flight control computers, and FADEC.
 * Manages mode transitions and control handoffs per DO-178C DAL A.
 * 
 * Key responsibilities:
 * - Coordinate autopilot mode changes for go-around
 * - Blend control commands from multiple sources
 * - Manage FADEC thrust commands
 * - Handle mode transition timing
 * - Monitor system health and failover
 * 
 * DAL: A (catastrophic failure condition)
 */
class CoupledGoAroundAutopilotIntegration {
public:
    /**
     * @brief Constructor
     */
    CoupledGoAroundAutopilotIntegration();
    
    /**
     * @brief Initialize the integration system
     * @param go_around_system Coupled go-around system
     * @param autopilot Autopilot flight director
     * @param fcc Flight control computer
     * @param fadec_manager FADEC system manager
     * @return Status code
     */
    StatusCode initialize(
        std::shared_ptr<CoupledGoAroundSystem> go_around_system,
        std::shared_ptr<AutopilotFlightDirector> autopilot,
        std::shared_ptr<FlightControlComputer> fcc,
        std::shared_ptr<avionics::systems::FADECSystemManager> fadec_manager
    );
    
    /**
     * @brief Update integration logic
     * @param state Current aircraft state
     * @param sensor_data Current sensor data
     * @return Status code
     */
    StatusCode update(const AircraftState& state, const SensorData& sensor_data);
    
    /**
     * @brief Activate coupled go-around through integration
     * @param pilot_commanded True if pilot pressed TOGA button
     * @return Status code
     */
    StatusCode activateCoupledGoAround(bool pilot_commanded = true);
    
    /**
     * @brief Get blended control commands
     * @return Control commands for FCC
     */
    ControlCommands getBlendedControlCommands() const;
    
    /**
     * @brief Get integration state
     * @return Current integration state
     */
    GoAroundIntegrationState getState() const;
    
    /**
     * @brief Check if system is ready for go-around
     * @return True if all systems ready
     */
    bool isReadyForGoAround() const;
    
    /**
     * @brief Get next autopilot mode after go-around
     * @return Next mode to transition to
     */
    AutopilotMode getPostGoAroundMode() const;
    
    /**
     * @brief Handle pilot override
     * @return Status code
     */
    StatusCode handlePilotOverride();
    
    /**
     * @brief Validate system integration
     * @return True if integration valid
     */
    bool validateIntegration() const;

private:
    // State management
    void transitionState(GoAroundIntegrationState new_state);
    void updateArmingState(const AircraftState& state);
    void updateActiveState(const AircraftState& state);
    void updateMonitoringState(const AircraftState& state);
    void updateTransitioningState(const AircraftState& state);
    
    // Command blending
    ControlCommands blendCommands(
        const ControlCommands& go_around_commands,
        const ControlCommands& autopilot_commands,
        double blend_factor
    );
    
    // Mode coordination
    StatusCode coordinateAutopilotMode();
    StatusCode preparePostGoAroundTransition();
    bool isGoAroundComplete() const;
    
    // FADEC coordination
    StatusCode coordinateFADECCommands();
    bool verifyThrustResponse() const;
    
    // Safety monitoring
    bool monitorSystemHealth() const;
    bool detectConflictingCommands() const;
    void handleSystemFailure();
    
    // Timing validation
    bool validateModeTransitionTiming() const;
    Milliseconds getStateElapsedTime() const;
    
    // Member variables
    GoAroundIntegrationState state_;
    GoAroundIntegrationState previous_state_;
    
    // System interfaces
    std::shared_ptr<CoupledGoAroundSystem> go_around_system_;
    std::shared_ptr<AutopilotFlightDirector> autopilot_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<avionics::systems::FADECSystemManager> fadec_manager_;
    std::shared_ptr<ModeTransitionHandler> transition_handler_;
    
    // Command tracking
    ControlCommands current_blended_commands_;
    ControlCommands last_go_around_commands_;
    ControlCommands last_autopilot_commands_;
    
    // State tracking
    AutopilotMode initial_autopilot_mode_;
    AutopilotMode target_post_go_around_mode_;
    AircraftState current_state_;
    
    // Timing
    TimePoint state_start_time_;
    TimePoint activation_time_;
    std::chrono::duration<double> time_in_state_;
    
    // Configuration
    double command_blend_rate_ = 5.0;      // Blend rate per second
    double current_blend_factor_ = 0.0;    // 0 = full autopilot, 1 = full go-around
    Milliseconds max_transition_time_ = 1000; // Max mode transition time
    
    // Safety flags
    bool pilot_override_active_ = false;
    bool system_failure_detected_ = false;
    uint32_t health_check_counter_ = 0;
    
    // Thread safety
    mutable std::mutex state_mutex_;
    std::atomic<bool> initialized_{false};
};

} // namespace ap

#endif // COUPLED_GO_AROUND_AUTOPILOT_INTEGRATION_H