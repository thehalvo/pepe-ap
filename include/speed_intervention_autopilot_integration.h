#ifndef SPEED_INTERVENTION_AUTOPILOT_INTEGRATION_H
#define SPEED_INTERVENTION_AUTOPILOT_INTEGRATION_H

#include "ap_types.h"
#include "speed_intervention_system.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include <memory>
#include <mutex>
#include <atomic>

namespace ap {

/**
 * @brief Speed intervention autopilot mode extensions
 * 
 * Extends AutopilotMode enum with speed-specific modes
 */
enum class SpeedAutopilotMode {
    SPEED_SELECT = 100,     // Speed select mode (IAS/MACH)
    SPEED_HOLD,             // Speed hold mode
    MANAGED_SPEED,          // FMS managed speed
    SPEED_PROTECTION        // Speed envelope protection active
};

/**
 * @brief Speed intervention autopilot integration
 * 
 * Integrates speed intervention system with autopilot flight director
 * Provides seamless mode transitions and control blending
 * 
 * DAL: B (hazardous failure condition)
 */
class SpeedInterventionAutopilotIntegration {
public:
    /**
     * @brief Constructor
     * @param speed_system Speed intervention system
     * @param flight_director Autopilot flight director
     * @param fcc Flight control computer
     */
    SpeedInterventionAutopilotIntegration(
        std::shared_ptr<SpeedInterventionSystem> speed_system,
        AutopilotFlightDirector* flight_director,
        FlightControlComputer* fcc);
    
    /**
     * @brief Initialize the integration
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Update integration logic
     * @param state Current aircraft state
     * @param dt Time delta
     * @return Status code
     */
    StatusCode update(const AircraftState& state, double dt);
    
    /**
     * @brief Enable speed intervention mode
     * @param mode Speed autopilot mode to enable
     * @param target_speed Target speed (if applicable)
     * @return Status code
     */
    StatusCode enableSpeedMode(SpeedAutopilotMode mode, Knots target_speed = 0.0);
    
    /**
     * @brief Disable speed intervention
     * @return Status code
     */
    StatusCode disableSpeedMode();
    
    /**
     * @brief Check if speed mode is active
     * @return true if speed intervention is active
     */
    bool isSpeedModeActive() const;
    
    /**
     * @brief Get current speed mode
     * @return Current speed autopilot mode
     */
    SpeedAutopilotMode getCurrentSpeedMode() const;
    
    /**
     * @brief Handle autopilot mode changes
     * @param new_mode New autopilot mode
     * @return Status code
     */
    StatusCode handleAutopilotModeChange(AutopilotMode new_mode);
    
    /**
     * @brief Get blended control commands
     * @return Control commands with speed intervention applied
     */
    ControlCommands getBlendedCommands() const;
    
    /**
     * @brief Set FMS computed speed
     * @param speed FMS speed target
     * @return Status code
     */
    StatusCode setFMSSpeed(Knots speed);
    
    struct IntegrationStatusData {
        bool active;
        SpeedAutopilotMode speed_mode;
        AutopilotMode base_mode;
        Knots target_speed;
        Knots current_speed;
        double blend_factor;
        bool protection_override;
        std::chrono::steady_clock::time_point last_update;
    };

    /**
     * @brief Get integration status
     * @return Integration status structure
     */
    IntegrationStatusData getStatus() const;

private:
    /**
     * @brief Validate speed mode compatibility with autopilot mode
     * @param speed_mode Speed intervention mode
     * @param ap_mode Autopilot mode
     * @return true if modes are compatible
     */
    bool validateModeCompatibility(SpeedAutopilotMode speed_mode, AutopilotMode ap_mode) const;
    
    /**
     * @brief Blend speed intervention commands with autopilot commands
     * @param speed_cmds Speed intervention commands
     * @param ap_cmds Autopilot commands
     * @param blend_factor Blending factor (0=AP only, 1=speed only)
     * @return Blended commands
     */
    ControlCommands blendCommands(const ControlCommands& speed_cmds,
                                 const ControlCommands& ap_cmds,
                                 double blend_factor) const;
    
    /**
     * @brief Calculate blend factor based on mode and conditions
     * @param state Current aircraft state
     * @return Blend factor (0-1)
     */
    double calculateBlendFactor(const AircraftState& state) const;
    
    /**
     * @brief Handle speed protection override
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode handleProtectionOverride(const AircraftState& state);
    
    /**
     * @brief Update performance metrics
     */
    void updateMetrics();
    
    // Member variables
    std::shared_ptr<SpeedInterventionSystem> speed_system_;
    AutopilotFlightDirector* flight_director_;
    FlightControlComputer* fcc_;
    
    // State
    std::atomic<bool> active_;
    SpeedAutopilotMode current_speed_mode_;
    AutopilotMode base_autopilot_mode_;
    double current_blend_factor_;
    ControlCommands blended_commands_;
    
    // Metrics
    std::atomic<size_t> mode_changes_;
    std::atomic<size_t> protection_overrides_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // SPEED_INTERVENTION_AUTOPILOT_INTEGRATION_H