#ifndef FLIGHT_DIRECTOR_CUE_CONSISTENCY_VALIDATOR_H
#define FLIGHT_DIRECTOR_CUE_CONSISTENCY_VALIDATOR_H

#include "ap_types.h"
#include "autopilot_flight_director.h"
#include <chrono>
#include <map>
#include <string>
#include <vector>
#include <mutex>
#include <cstdint>

namespace ap {

/**
 * @brief FR-AFDM-07 Requirement: The system shall maintain flight director guidance
 *        cues consistent with the active autopilot mode.
 *
 * This validator ensures that the flight director pitch and roll command bar outputs
 * are always consistent with the currently active autopilot mode, including:
 * - Mode-specific guidance command generation
 * - Proper behavior during mode transitions
 * - Correct behavior when mode is NONE (no active mode)
 * - Timing requirements for cue updates after mode changes
 *
 * DO-178C DAL B compliance for mode management functions
 *
 * @requirement FR-AFDM-07: The system shall maintain flight director guidance cues
 *              consistent with the active autopilot mode.
 */

/**
 * @brief Flight director cue sample for validation tracking
 */
struct FlightDirectorCueSample {
    AutopilotMode active_mode;              ///< Active autopilot mode when sample was taken
    double pitch_command;                   ///< FD pitch command bar value (degrees)
    double roll_command;                    ///< FD roll command bar value (degrees)
    double pitch_angle_command;             ///< Commanded pitch angle (degrees)
    double bank_angle_command;              ///< Commanded bank angle (degrees)
    std::chrono::steady_clock::time_point timestamp;  ///< Sample timestamp
    bool cue_valid;                         ///< True if cue data is valid
    bool mode_consistent;                   ///< True if cue is consistent with mode
    std::string inconsistency_reason;       ///< Reason for inconsistency (if any)
};

/**
 * @brief Mode transition tracking for FD cue validation
 */
struct FDModeTransitionRecord {
    AutopilotMode from_mode;                ///< Previous autopilot mode
    AutopilotMode to_mode;                  ///< New autopilot mode
    std::chrono::steady_clock::time_point transition_time;  ///< Time of mode change
    std::chrono::steady_clock::time_point cue_update_time;  ///< Time FD cues were updated
    double cue_update_latency_ms;           ///< Latency from mode change to cue update
    bool cue_update_successful;             ///< True if cues updated successfully
    FlightDirectorCueSample pre_transition_cue;   ///< Cue state before transition
    FlightDirectorCueSample post_transition_cue;  ///< Cue state after transition
};

/**
 * @brief FR-AFDM-07 validation results structure
 */
struct FDCueConsistencyValidationResult {
    bool overall_pass;                      ///< True if all validations passed
    uint32_t total_samples_validated;       ///< Total number of samples validated
    uint32_t consistent_samples;            ///< Number of mode-consistent samples
    uint32_t inconsistent_samples;          ///< Number of mode-inconsistent samples
    uint32_t mode_transitions_validated;    ///< Number of mode transitions validated
    uint32_t mode_transitions_passed;       ///< Transitions with proper cue updates
    double consistency_rate_percent;        ///< Percentage of consistent samples
    double average_cue_update_latency_ms;   ///< Average cue update latency after mode change
    double max_cue_update_latency_ms;       ///< Maximum cue update latency observed
    std::vector<std::string> failure_details;  ///< Details of any validation failures
    std::chrono::steady_clock::time_point validation_timestamp;
};

/**
 * @brief Expected cue behavior for each autopilot mode
 */
struct ModeExpectedCueBehavior {
    AutopilotMode mode;                     ///< Autopilot mode
    bool pitch_cue_active;                  ///< True if pitch cue should be active
    bool roll_cue_active;                   ///< True if roll cue should be active
    double min_pitch_command;               ///< Minimum expected pitch command
    double max_pitch_command;               ///< Maximum expected pitch command
    double min_roll_command;                ///< Minimum expected roll command
    double max_roll_command;                ///< Maximum expected roll command
    std::string description;                ///< Mode behavior description
};

/**
 * @brief Flight Director Cue Consistency Validator
 *
 * Implements validation of FR-AFDM-07 requirement ensuring that flight director
 * guidance cues (pitch/roll command bars) are always consistent with the
 * currently active autopilot mode.
 *
 * Key validations:
 * 1. Cue values are appropriate for the active mode
 * 2. Cues are zero/neutral when mode is NONE
 * 3. Cues transition correctly during mode changes
 * 4. Cue update latency meets timing requirements
 *
 * @requirement FR-AFDM-07
 * @dal B - Hazardous failure condition (incorrect FD guidance could lead to pilot confusion)
 */
class FlightDirectorCueConsistencyValidator {
public:
    /**
     * @brief Constructor
     */
    FlightDirectorCueConsistencyValidator();

    /**
     * @brief Destructor
     */
    ~FlightDirectorCueConsistencyValidator() = default;

    /**
     * @brief Initialize the validator
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Validate FD cues against current active mode
     *
     * @param active_mode Current active autopilot mode
     * @param fd_commands Current FD command outputs
     * @param aircraft_state Current aircraft state
     * @return True if cues are consistent with mode, false otherwise
     *
     * @requirement FR-AFDM-07
     */
    bool validateCueConsistency(AutopilotMode active_mode,
                                const ControlCommands& fd_commands,
                                const AircraftState& aircraft_state);

    /**
     * @brief Validate FD cue behavior during mode transition
     *
     * @param from_mode Previous autopilot mode
     * @param to_mode New autopilot mode
     * @param pre_transition_commands FD commands before transition
     * @param post_transition_commands FD commands after transition
     * @param transition_time Time of mode transition
     * @param cue_update_time Time when FD cues were updated
     * @return True if transition behavior is correct, false otherwise
     *
     * @requirement FR-AFDM-07
     */
    bool validateModeTransitionCues(AutopilotMode from_mode,
                                    AutopilotMode to_mode,
                                    const ControlCommands& pre_transition_commands,
                                    const ControlCommands& post_transition_commands,
                                    std::chrono::steady_clock::time_point transition_time,
                                    std::chrono::steady_clock::time_point cue_update_time);

    /**
     * @brief Validate FD cues when mode is NONE
     *
     * When no autopilot mode is active, FD cues should be neutral/zero
     *
     * @param fd_commands Current FD command outputs
     * @return True if cues are properly neutral, false otherwise
     *
     * @requirement FR-AFDM-07
     */
    bool validateNoneModesCues(const ControlCommands& fd_commands);

    /**
     * @brief Record a cue sample for validation tracking
     *
     * @param active_mode Current active mode
     * @param fd_commands Current FD commands
     * @param is_consistent Whether cue was validated as consistent
     * @param inconsistency_reason Reason if inconsistent
     */
    void recordCueSample(AutopilotMode active_mode,
                        const ControlCommands& fd_commands,
                        bool is_consistent,
                        const std::string& inconsistency_reason = "");

    /**
     * @brief Record a mode transition for validation tracking
     *
     * @param from_mode Previous mode
     * @param to_mode New mode
     * @param pre_cue Cue state before transition
     * @param post_cue Cue state after transition
     * @param transition_time Time of transition
     * @param cue_update_time Time cues were updated
     */
    void recordModeTransition(AutopilotMode from_mode,
                             AutopilotMode to_mode,
                             const FlightDirectorCueSample& pre_cue,
                             const FlightDirectorCueSample& post_cue,
                             std::chrono::steady_clock::time_point transition_time,
                             std::chrono::steady_clock::time_point cue_update_time);

    /**
     * @brief Get validation results for FR-AFDM-07
     * @return Validation results structure
     */
    FDCueConsistencyValidationResult getValidationResults() const;

    /**
     * @brief Get all recorded cue samples
     * @return Vector of cue samples
     */
    std::vector<FlightDirectorCueSample> getCueSamples() const;

    /**
     * @brief Get all recorded mode transitions
     * @return Vector of mode transition records
     */
    std::vector<FDModeTransitionRecord> getModeTransitionRecords() const;

    /**
     * @brief Clear all recorded samples and reset counters
     */
    void reset();

    /**
     * @brief Generate DO-178C certification report for FR-AFDM-07
     * @return Formatted certification report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Get expected cue behavior for a specific mode
     * @param mode Autopilot mode to query
     * @return Expected cue behavior for the mode
     */
    ModeExpectedCueBehavior getExpectedCueBehavior(AutopilotMode mode) const;

    /**
     * @brief Set maximum allowed cue update latency after mode change
     * @param max_latency_ms Maximum latency in milliseconds
     */
    void setMaxCueUpdateLatency(double max_latency_ms);

    /**
     * @brief Get maximum allowed cue update latency
     * @return Maximum latency in milliseconds
     */
    double getMaxCueUpdateLatency() const;

    /**
     * @brief Check if validation has detected any failures
     * @return True if any validation failures detected
     */
    bool hasValidationFailures() const;

    /**
     * @brief Get count of validation failures
     * @return Number of validation failures
     */
    uint32_t getValidationFailureCount() const;

private:
    /**
     * @brief Initialize expected cue behaviors for all modes
     */
    void initializeExpectedCueBehaviors();

    /**
     * @brief Check if pitch command is valid for mode
     * @param mode Active mode
     * @param pitch_command Pitch command value
     * @param aircraft_state Current aircraft state
     * @return True if pitch command is valid for mode
     */
    bool isPitchCommandValidForMode(AutopilotMode mode,
                                   double pitch_command,
                                   const AircraftState& aircraft_state) const;

    /**
     * @brief Check if roll command is valid for mode
     * @param mode Active mode
     * @param roll_command Roll command value
     * @param aircraft_state Current aircraft state
     * @return True if roll command is valid for mode
     */
    bool isRollCommandValidForMode(AutopilotMode mode,
                                  double roll_command,
                                  const AircraftState& aircraft_state) const;

    /**
     * @brief Get mode name string for reporting
     * @param mode Autopilot mode
     * @return Mode name string
     */
    std::string getModeName(AutopilotMode mode) const;

    /**
     * @brief Calculate cue update latency in milliseconds
     * @param transition_time Mode transition time
     * @param cue_update_time Cue update time
     * @return Latency in milliseconds
     */
    double calculateCueUpdateLatency(
        std::chrono::steady_clock::time_point transition_time,
        std::chrono::steady_clock::time_point cue_update_time) const;

    FDCueConsistencyValidationResult getValidationResultsUnlocked() const;

    // Configuration
    double max_cue_update_latency_ms_;      ///< Maximum allowed cue update latency (default 100ms)
    static constexpr double NEUTRAL_CUE_TOLERANCE = 0.01;  ///< Tolerance for neutral cue check
    static constexpr double DEFAULT_MAX_LATENCY_MS = 100.0; ///< Default max cue update latency

    // Expected cue behaviors by mode
    std::map<AutopilotMode, ModeExpectedCueBehavior> expected_behaviors_;

    // Validation tracking
    std::vector<FlightDirectorCueSample> cue_samples_;
    std::vector<FDModeTransitionRecord> mode_transitions_;
    uint32_t total_validations_;
    uint32_t consistent_count_;
    uint32_t inconsistent_count_;
    uint32_t transition_validations_;
    uint32_t transition_pass_count_;
    double total_cue_latency_ms_;

    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // FLIGHT_DIRECTOR_CUE_CONSISTENCY_VALIDATOR_H
