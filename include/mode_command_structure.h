#ifndef MODE_COMMAND_STRUCTURE_H
#define MODE_COMMAND_STRUCTURE_H

#include "ap_types.h"
#include "fms_interface.h"
#include <chrono>
#include <string>
#include <optional>
#include <vector>

namespace ap {

/**
 * @brief Mode-specific command types for discrete mode command generation
 */
enum class ModeCommandType : uint8_t {
    PITCH_COMMAND,          // Direct pitch angle command
    ROLL_COMMAND,          // Direct roll angle command
    HEADING_COMMAND,       // Heading hold command
    ALTITUDE_COMMAND,      // Altitude hold/change command
    VERTICAL_SPEED_COMMAND,// Vertical speed command
    TRACK_COMMAND,         // Track angle command (FMS)
    PATH_COMMAND,         // 3D path following command (FMS)
    SPEED_COMMAND,        // Speed hold/change command
    FLIGHT_PATH_ANGLE,    // Flight path angle command
    LATERAL_DEVIATION,    // Lateral deviation correction
    VERTICAL_DEVIATION,   // Vertical deviation correction
    GO_AROUND_SEQUENCE,   // Go-around sequence initiation
    APPROACH_SEQUENCE     // Approach sequence command
};

/**
 * @brief Command priority levels for arbitration between multiple active modes
 */
enum class CommandPriority : uint8_t {
    CRITICAL = 0,      // Safety-critical commands (envelope protection)
    HIGH = 1,          // High priority (go-around, windshear)
    NORMAL = 2,        // Normal mode commands
    LOW = 3,           // Low priority advisory commands
    ADVISORY = 4       // Advisory only, no direct control
};

/**
 * @brief Command validation status for safety checking
 */
enum class CommandValidationStatus : uint8_t {
    VALID,                    // Command is valid and safe
    EXCEEDS_LIMITS,          // Command exceeds aircraft limits
    INVALID_CONFIGURATION,   // Invalid for current configuration
    CONFLICTING_COMMANDS,    // Conflicts with other active commands
    DEGRADED_ACCURACY,      // Valid but with degraded accuracy
    PENDING_VALIDATION     // Validation in progress
};

/**
 * @brief Base structure for all mode commands
 */
struct ModeCommandBase {
    AutopilotMode source_mode;              // Mode generating this command
    ModeCommandType command_type;           // Type of command
    CommandPriority priority;               // Command priority
    std::chrono::steady_clock::time_point timestamp;  // Command generation time
    uint32_t sequence_number;               // Command sequence for tracking
    CommandValidationStatus validation_status;  // Validation status
    std::string validation_message;         // Validation details
    bool requires_pilot_confirmation;       // True if pilot must confirm
};

/**
 * @brief Lateral navigation command structure
 */
struct LateralModeCommand : public ModeCommandBase {
    double target_heading_deg = 0.0;        // Target magnetic heading
    double target_track_deg = 0.0;          // Target ground track
    double target_bank_angle_deg = 0.0;     // Target bank angle
    double cross_track_error_nm = 0.0;      // Cross-track error
    double track_angle_error_deg = 0.0;     // Track angle error
    double turn_radius_nm = 0.0;            // Turn radius for path
    double intercept_angle_deg = 0.0;       // Intercept angle for capture
    bool track_mode_active = false;         // True if tracking vs heading
    std::string waypoint_id;                // Target waypoint ID (FMS)
};

/**
 * @brief Vertical navigation command structure
 */
struct VerticalModeCommand : public ModeCommandBase {
    double target_altitude_ft = 0.0;        // Target altitude
    double target_vertical_speed_fpm = 0.0; // Target vertical speed
    double target_flight_path_angle_deg = 0.0; // Target FPA
    double altitude_error_ft = 0.0;         // Current altitude error
    double vertical_deviation_ft = 0.0;     // Path deviation
    double energy_error = 0.0;              // Total energy error
    bool altitude_capture_armed = false;    // Altitude capture armed
    bool top_of_descent_reached = false;    // TOD reached (VNAV)
    double time_to_level_off_sec = 0.0;     // Time to level off
};

/**
 * @brief Speed/energy management command structure
 */
struct SpeedModeCommand : public ModeCommandBase {
    double target_airspeed_kts = 0.0;       // Target indicated airspeed
    double target_mach_number = 0.0;        // Target Mach number
    double speed_error_kts = 0.0;           // Current speed error
    bool mach_mode_active = false;          // Mach vs IAS mode
    bool speed_protection_active = false;   // Speed protection engaged
    double min_safe_speed_kts = 0.0;        // Minimum safe speed
    double max_safe_speed_kts = 0.0;        // Maximum safe speed
};

/**
 * @brief Combined FMS navigation command structure
 */
struct FMSNavigationCommand : public ModeCommandBase {
    LateralModeCommand lateral_command;     // Lateral guidance
    VerticalModeCommand vertical_command;   // Vertical guidance
    SpeedModeCommand speed_command;         // Speed guidance
    std::string active_waypoint_id;         // Current waypoint
    std::string next_waypoint_id;           // Next waypoint
    double distance_to_waypoint_nm = 0.0;   // Distance to active WPT
    double time_to_waypoint_sec = 0.0;      // ETA to waypoint
    bool waypoint_sequencing_armed = false; // Auto-sequencing armed
    std::string active_procedure;           // Active procedure (SID/STAR/APP)
};

/**
 * @brief Approach mode command structure
 */
struct ApproachModeCommand : public ModeCommandBase {
    enum class ApproachType : uint8_t {
        ILS,            // ILS approach
        RNAV,           // RNAV/GPS approach
        VOR,            // VOR approach
        VISUAL,         // Visual approach
        CIRCLING        // Circling approach
    };

    ApproachType approach_type;
    double localizer_deviation_dots = 0.0;  // LOC deviation
    double glideslope_deviation_dots = 0.0; // G/S deviation
    double decision_height_ft = 0.0;        // Decision height
    double distance_to_threshold_nm = 0.0;  // Distance to runway
    bool localizer_captured = false;        // LOC captured
    bool glideslope_captured = false;       // G/S captured
    bool decision_height_reached = false;   // At DH
    std::string runway_id;                  // Target runway
};

/**
 * @brief Go-around command sequence structure
 */
struct GoAroundCommand : public ModeCommandBase {
    enum class GoAroundPhase : uint8_t {
        INITIATION,     // GA button pressed
        ROTATION,       // Pitch up phase
        ACCELERATION,   // Speed increase
        CLIMB_OUT      // Climb to safe altitude
    };

    GoAroundPhase current_phase;
    double target_pitch_deg = 0.0;          // GA pitch target
    double target_speed_kts = 0.0;          // GA speed target
    double safe_altitude_ft = 0.0;          // Initial safe altitude
    bool gear_retracted = false;            // Gear up
    bool flaps_retracted = false;           // Flaps up
    uint32_t phase_timer_sec = 0;           // Phase duration
};

class ModeCommandEnvelopePrelimiter;
struct AircraftConfiguration;

/**
 * @brief Discrete mode command generator interface
 *
 * Generates specific, validated commands for each autopilot mode
 * ensuring compliance with DO-178C requirements for mode logic.
 *
 * Includes PR-AFDM-06 compliant envelope pre-limiting for pitch, roll,
 * and bank commands before they reach the Flight Envelope Protection system.
 *
 * Requirement: PR-AFDM-06 (Limit mode command outputs within safe envelope)
 */
class DiscreteModeCommandGenerator {
public:
    /**
     * @brief Initialize the envelope pre-limiter with aircraft configuration
     * @param config Aircraft configuration for limit calculation
     *
     * Requirement: PR-AFDM-06 (Mode command envelope pre-limiting)
     */
    static void initializePrelimiter(const AircraftConfiguration& config);

    /**
     * @brief Enable or disable the envelope pre-limiter
     * @param enabled True to enable pre-limiting, false to disable
     */
    static void setPrelimiterEnabled(bool enabled);

    /**
     * @brief Check if envelope pre-limiter is enabled
     * @return True if pre-limiter is enabled
     */
    static bool isPrelimiterEnabled();

    /**
     * @brief Get the envelope pre-limiter instance
     * @return Pointer to pre-limiter, or nullptr if not initialized
     */
    static ModeCommandEnvelopePrelimiter* getPrelimiter();
    /**
     * @brief Generate altitude hold mode commands
     * @param current_state Current aircraft state
     * @param target_altitude Target altitude in feet
     * @return Validated mode command
     */
    static VerticalModeCommand generateAltitudeHoldCommand(
        const AircraftState& current_state,
        double target_altitude);

    /**
     * @brief Generate heading hold mode commands
     * @param current_state Current aircraft state
     * @param target_heading Target heading in degrees
     * @return Validated mode command
     */
    static LateralModeCommand generateHeadingHoldCommand(
        const AircraftState& current_state,
        double target_heading);

    /**
     * @brief Generate LNAV mode commands from FMS data
     * @param current_state Current aircraft state
     * @param lateral_guidance FMS lateral guidance
     * @return Validated mode command
     */
    static LateralModeCommand generateLNAVCommand(
        const AircraftState& current_state,
        const LateralGuidanceCommand& lateral_guidance);

    /**
     * @brief Generate VNAV mode commands from FMS data
     * @param current_state Current aircraft state
     * @param vertical_guidance FMS vertical guidance
     * @return Validated mode command
     */
    static VerticalModeCommand generateVNAVCommand(
        const AircraftState& current_state,
        const VerticalGuidanceCommand& vertical_guidance);

    /**
     * @brief Generate approach mode commands
     * @param current_state Current aircraft state
     * @param approach_data Approach-specific data
     * @return Validated approach command
     */
    static ApproachModeCommand generateApproachCommand(
        const AircraftState& current_state,
        const ApproachModeCommand& approach_data);

    /**
     * @brief Generate go-around sequence commands
     * @param current_state Current aircraft state
     * @param phase Current go-around phase
     * @return Validated go-around command
     */
    static GoAroundCommand generateGoAroundCommand(
        const AircraftState& current_state,
        GoAroundCommand::GoAroundPhase phase);

    /**
     * @brief Generate vertical speed mode commands
     * @param current_state Current aircraft state
     * @param target_vs Target vertical speed in fpm
     * @return Validated mode command
     */
    static VerticalModeCommand generateVerticalSpeedCommand(
        const AircraftState& current_state,
        double target_vs);

    /**
     * @brief Generate flight path angle mode commands
     * @param current_state Current aircraft state
     * @param target_fpa Target FPA in degrees
     * @return Validated mode command
     */
    static VerticalModeCommand generateFPACommand(
        const AircraftState& current_state,
        double target_fpa);

    /**
     * @brief Generate speed hold mode commands
     * @param current_state Current aircraft state
     * @param target_speed Target speed in knots
     * @param use_mach Use Mach number instead of IAS
     * @return Validated speed command
     */
    static SpeedModeCommand generateSpeedCommand(
        const AircraftState& current_state,
        double target_speed,
        bool use_mach = false);

    /**
     * @brief Validate mode command against flight envelope
     * @param command Command to validate
     * @param current_state Current aircraft state
     * @return Validation status
     */
    template<typename CommandType>
    static CommandValidationStatus validateCommand(
        const CommandType& command,
        const AircraftState& current_state);

    /**
     * @brief Resolve conflicts between multiple active commands
     * @param commands Vector of active commands
     * @return Prioritized, non-conflicting command set
     */
    static std::vector<ModeCommandBase*> resolveCommandConflicts(
        const std::vector<ModeCommandBase*>& commands);
};

/**
 * @brief Mode transition command structure
 */
struct ModeTransitionCommand {
    AutopilotMode from_mode;
    AutopilotMode to_mode;
    std::chrono::steady_clock::time_point request_time;
    std::chrono::steady_clock::time_point execution_time;
    bool smooth_transition_required;
    double transition_duration_sec;
    std::vector<ModeCommandBase*> transition_commands;
    std::string transition_conditions;
    bool pilot_action_required;
};

} // namespace ap

#endif // MODE_COMMAND_STRUCTURE_H