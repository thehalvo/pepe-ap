#ifndef AUTOPILOT_FLIGHT_DIRECTOR_H
#define AUTOPILOT_FLIGHT_DIRECTOR_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Mode transition struct defining a valid transition between modes
 */
struct ModeTransition {
    AutopilotMode from_mode;
    AutopilotMode to_mode;
    bool is_valid;
    std::string condition_description;
};

/**
 * @brief Flight Director Mode annunciation status
 */
struct ModeAnnunciation {
    AutopilotMode mode;
    bool active;
    bool armed;
    std::chrono::steady_clock::time_point activation_time;
    std::chrono::steady_clock::time_point deactivation_time;
};

/**
 * @brief Autopilot Flight Director and Mode Manager
 * 
 * Manages autopilot modes, transitions, and pilot interface
 * Meets requirements from section 2.1 to 2.4 of the specification.
 * 
 * DAL: B (hazardous failure condition)
 */
class AutopilotFlightDirector {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit AutopilotFlightDirector(const AircraftConfiguration& config);
    
    ~AutopilotFlightDirector();
    
    /**
     * @brief Initialize the autopilot flight director
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Process pilot inputs and current state to update modes
     * @param state Current aircraft state
     * @param pilot_input Any pilot control inputs
     * @return Status code indicating success or failure
     */
    StatusCode processInputs(const AircraftState& state, const ControlCommands& pilot_input);
    
    /**
     * @brief Get the current active mode
     * @return Current active autopilot mode
     */
    AutopilotMode getActiveMode() const;
    
    /**
     * @brief Attempt to engage a specific mode
     * @param mode Mode to engage
     * @return Status code indicating success or failure
     */
    StatusCode engageMode(AutopilotMode mode);
    
    /**
     * @brief Arm a specific mode for future engagement
     * @param mode Mode to arm
     * @return Status code indicating success or failure
     */
    StatusCode armMode(AutopilotMode mode);
    
    /**
     * @brief Disengage all autopilot modes
     * @return Status code indicating success or failure
     */
    StatusCode disengageAll();
    
    /**
     * @brief Check if a specific mode is active
     * @param mode Mode to check
     * @return true if the mode is active, false otherwise
     */
    bool isModeActive(AutopilotMode mode) const;
    
    /**
     * @brief Check if a specific mode is armed
     * @param mode Mode to check
     * @return true if the mode is armed, false otherwise
     */
    bool isModeArmed(AutopilotMode mode) const;
    
    /**
     * @brief Get all active and armed mode annunciations
     * @return Vector of mode annunciations
     */
    std::vector<ModeAnnunciation> getModeAnnunciations() const;
    
    /**
     * @brief Process pilot override of autopilot
     * @param override_active true if pilot is overriding, false otherwise
     * @return Status code indicating success or failure
     */
    StatusCode processPilotOverride(bool override_active);
    
    /**
     * @brief Set target values for various modes
     * @param mode Mode to set target for
     * @param target_value Target value (interpreted based on mode)
     * @return Status code indicating success or failure
     */
    StatusCode setModeTarget(AutopilotMode mode, double target_value);
    
    /**
     * @brief Get the current target value for a mode
     * @param mode Mode to get target for
     * @return Target value (returns 0.0 if mode is not active)
     */
    double getModeTarget(AutopilotMode mode) const;

private:
    /**
     * @brief Check if a mode transition is valid
     * @param from_mode Current mode
     * @param to_mode Target mode
     * @return true if transition is valid, false otherwise
     */
    bool isTransitionValid(AutopilotMode from_mode, AutopilotMode to_mode) const;
    
    /**
     * @brief Perform a mode transition
     * @param to_mode Target mode
     * @return Status code indicating success or failure
     */
    StatusCode performTransition(AutopilotMode to_mode);
    
    /**
     * @brief Notify of mode change
     * @param old_mode Previous mode
     * @param new_mode New mode
     */
    void notifyModeChange(AutopilotMode old_mode, AutopilotMode new_mode);
    
    /**
     * @brief Update mode annunciations
     * @param mode Mode to update
     * @param active true if mode is active, false otherwise
     * @param armed true if mode is armed, false otherwise
     */
    void updateModeAnnunciation(AutopilotMode mode, bool active, bool armed);

    // Current mode state
    AutopilotMode active_mode_;
    std::map<AutopilotMode, bool> armed_modes_;
    
    // Mode targets
    std::map<AutopilotMode, double> mode_targets_;
    
    // Mode annunciations
    std::map<AutopilotMode, ModeAnnunciation> mode_annunciations_;
    
    // Valid mode transitions
    std::vector<ModeTransition> valid_transitions_;
    
    // Timing
    std::chrono::steady_clock::time_point last_mode_change_time_;
    
    // Pilot override state
    bool pilot_override_active_;
    
    // Aircraft configuration
    AircraftConfiguration aircraft_config_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Flight Director Mode Logic
 * 
 * Implements the high-level mode logic for the autopilot
 * 
 * DAL: B (hazardous failure condition)
 */
class ModeLogic {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit ModeLogic(const AircraftConfiguration& config);
    
    ~ModeLogic() = default;
    
    /**
     * @brief Initialize the mode logic
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Process the current state and mode to generate target values
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @param target_value Target value for the mode
     * @return AutopilotCommands structure with target values for FCC
     */
    ControlCommands generateCommands(const AircraftState& state, AutopilotMode mode, double target_value);
    
    /**
     * @brief Check if the current state is valid for a specific mode
     * @param state Current aircraft state
     * @param mode Mode to check
     * @return true if valid, false otherwise
     */
    bool isStateValidForMode(const AircraftState& state, AutopilotMode mode) const;

private:
    // Specific mode logic functions
    ControlCommands generateAltitudeHoldCommands(const AircraftState& state, double target_altitude);
    ControlCommands generateHeadingHoldCommands(const AircraftState& state, double target_heading);
    ControlCommands generateApproachCommands(const AircraftState& state, double target_value);
    ControlCommands generateGoAroundCommands(const AircraftState& state, double target_value);
    ControlCommands generateClimbCommands(const AircraftState& state, double target_vertical_speed);
    ControlCommands generateDescentCommands(const AircraftState& state, double target_vertical_speed);
    
    // Aircraft configuration
    AircraftConfiguration aircraft_config_;
};

} // namespace ap

#endif // AUTOPILOT_FLIGHT_DIRECTOR_H