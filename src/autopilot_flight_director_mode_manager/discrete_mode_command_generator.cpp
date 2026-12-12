#include "mode_command_structure.h"
#include "go_around_guidance.h"
#include "flight_envelope_protection.h"
#include "mode_command_envelope_prelimiter.h"
#include <cmath>
#include <algorithm>

namespace ap {

namespace {
    std::unique_ptr<ModeCommandEnvelopePrelimiter> g_prelimiter = nullptr;
    AircraftConfiguration g_default_config;
    bool g_prelimiter_initialized = false;

    ModeCommandEnvelopePrelimiter* getOrCreatePrelimiter() {
        if (!g_prelimiter) {
            g_prelimiter = std::make_unique<ModeCommandEnvelopePrelimiter>(g_default_config);
            g_prelimiter->initialize();
            g_prelimiter_initialized = true;
        }
        return g_prelimiter.get();
    }
}

void DiscreteModeCommandGenerator::initializePrelimiter(const AircraftConfiguration& config) {
    g_default_config = config;
    g_prelimiter = std::make_unique<ModeCommandEnvelopePrelimiter>(config);
    g_prelimiter->initialize();
    g_prelimiter_initialized = true;
}

void DiscreteModeCommandGenerator::setPrelimiterEnabled(bool enabled) {
    if (g_prelimiter) {
        g_prelimiter->setEnabled(enabled);
    }
}

bool DiscreteModeCommandGenerator::isPrelimiterEnabled() {
    return g_prelimiter && g_prelimiter->isEnabled();
}

ModeCommandEnvelopePrelimiter* DiscreteModeCommandGenerator::getPrelimiter() {
    return g_prelimiter.get();
}

VerticalModeCommand DiscreteModeCommandGenerator::generateAltitudeHoldCommand(
    const AircraftState& current_state,
    double target_altitude) {

    VerticalModeCommand command;
    command.source_mode = AutopilotMode::ALTITUDE_HOLD;
    command.command_type = ModeCommandType::ALTITUDE_COMMAND;
    command.priority = CommandPriority::NORMAL;
    command.timestamp = std::chrono::steady_clock::now();
    command.sequence_number = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            command.timestamp.time_since_epoch()).count());

    // Calculate altitude error and required vertical speed
    command.target_altitude_ft = target_altitude;
    command.altitude_error_ft = target_altitude - current_state.altitude;

    // Calculate capture vertical speed based on altitude error
    // Use smooth exponential capture law
    const double capture_gain = 0.05; // 1/20 altitude error per second
    const double max_capture_vs = 1000.0; // Max 1000 fpm for capture

    command.target_vertical_speed_fpm =
        std::max(-max_capture_vs,
        std::min(max_capture_vs,
            capture_gain * command.altitude_error_ft * 60.0));

    // Determine if altitude capture should be armed
    const double capture_threshold = 1000.0; // Start capture 1000ft before target
    command.altitude_capture_armed =
        std::abs(command.altitude_error_ft) < capture_threshold;

    // Calculate time to level off
    if (std::abs(command.target_vertical_speed_fpm) > 10.0) {
        command.time_to_level_off_sec =
            std::abs(command.altitude_error_ft) * 60.0 /
            std::abs(command.target_vertical_speed_fpm);
    }

    // Validate command
    if (target_altitude < 0 || target_altitude > 50000.0) {
        command.validation_status = CommandValidationStatus::EXCEEDS_LIMITS;
        command.validation_message = "Target altitude out of range";
    } else if (current_state.altitude < 200.0 && target_altitude < current_state.altitude) {
        command.validation_status = CommandValidationStatus::INVALID_CONFIGURATION;
        command.validation_message = "Cannot descend below 200ft AGL";
    } else {
        command.validation_status = CommandValidationStatus::VALID;
    }

    auto* prelimiter = getOrCreatePrelimiter();
    if (prelimiter && prelimiter->isEnabled()) {
        prelimiter->update(current_state);
        command = prelimiter->preLimitVerticalCommand(command, current_state);
    }

    return command;
}

LateralModeCommand DiscreteModeCommandGenerator::generateHeadingHoldCommand(
    const AircraftState& current_state,
    double target_heading) {

    LateralModeCommand command;
    command.source_mode = AutopilotMode::HEADING_HOLD;
    command.command_type = ModeCommandType::HEADING_COMMAND;
    command.priority = CommandPriority::NORMAL;
    command.timestamp = std::chrono::steady_clock::now();
    command.sequence_number = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            command.timestamp.time_since_epoch()).count());

    // Normalize target heading to 0-360 range
    while (target_heading < 0.0) target_heading += 360.0;
    while (target_heading >= 360.0) target_heading -= 360.0;
    command.target_heading_deg = target_heading;

    // Calculate heading error (shortest path)
    double heading_error = target_heading - current_state.attitude.yaw;
    if (heading_error > 180.0) heading_error -= 360.0;
    if (heading_error < -180.0) heading_error += 360.0;

    // Calculate required bank angle using standard rate turn logic
    // Standard rate = 3 deg/sec, Bank angle = TAS(kts) * rate / 10 + 7
    const double standard_rate = 3.0; // degrees per second
    const double tas_factor = current_state.airspeed / 10.0;
    const double max_bank = 25.0; // Maximum bank angle for heading mode

    // Proportional bank angle based on heading error
    double desired_bank = heading_error * 0.5; // 0.5 deg bank per deg error

    // Apply standard rate turn limits
    double rate_limited_bank = tas_factor * standard_rate + 7.0;
    desired_bank = std::max(-rate_limited_bank, std::min(rate_limited_bank, desired_bank));

    // Apply maximum bank angle limit
    command.target_bank_angle_deg = std::max(-max_bank, std::min(max_bank, desired_bank));

    // Calculate turn radius for current speed and bank angle
    if (std::abs(command.target_bank_angle_deg) > 0.1) {
        // Turn radius in NM = V²/(11.26 * tan(bank))
        double bank_rad = command.target_bank_angle_deg * M_PI / 180.0;
        command.turn_radius_nm = (current_state.airspeed * current_state.airspeed) /
            (11.26 * std::tan(bank_rad));
    }

    // Set intercept angle for smooth capture
    command.intercept_angle_deg = std::min(45.0, std::abs(heading_error));

    // Validate command
    if (current_state.airspeed < 60.0) {
        command.validation_status = CommandValidationStatus::INVALID_CONFIGURATION;
        command.validation_message = "Airspeed too low for heading mode";
    } else if (std::abs(current_state.attitude.pitch) > 25.0) {
        command.validation_status = CommandValidationStatus::INVALID_CONFIGURATION;
        command.validation_message = "Pitch attitude exceeds limits for heading mode";
    } else {
        command.validation_status = CommandValidationStatus::VALID;
    }

    auto* prelimiter = getOrCreatePrelimiter();
    if (prelimiter && prelimiter->isEnabled()) {
        prelimiter->update(current_state);
        command = prelimiter->preLimitLateralCommand(command, current_state);
    }

    return command;
}

LateralModeCommand DiscreteModeCommandGenerator::generateLNAVCommand(
    const AircraftState& current_state,
    const LateralGuidanceCommand& lateral_guidance) {

    LateralModeCommand command;
    command.source_mode = AutopilotMode::LNAV;
    command.command_type = ModeCommandType::TRACK_COMMAND;
    command.priority = CommandPriority::NORMAL;
    command.timestamp = std::chrono::steady_clock::now();
    command.sequence_number = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            command.timestamp.time_since_epoch()).count());

    // Validate FMS guidance
    if (!lateral_guidance.guidance_valid) {
        command.validation_status = CommandValidationStatus::INVALID_CONFIGURATION;
        command.validation_message = "FMS lateral guidance invalid";
        return command;
    }

    // Use FMS-provided track and cross-track error
    command.target_track_deg = lateral_guidance.target_track;
    command.cross_track_error_nm = lateral_guidance.cross_track_error_nm;
    command.track_angle_error_deg = lateral_guidance.track_angle_error_deg;
    command.track_mode_active = true;
    command.waypoint_id = lateral_guidance.active_waypoint_id;

    // Calculate intercept heading to minimize cross-track error
    // Intercept angle proportional to cross-track error
    const double max_intercept = 45.0; // Maximum intercept angle
    const double intercept_gain = 30.0; // 30 deg per NM error

    double intercept_angle = intercept_gain * command.cross_track_error_nm;
    intercept_angle = std::max(-max_intercept, std::min(max_intercept, intercept_angle));

    command.target_heading_deg = command.target_track_deg - intercept_angle;

    // Normalize heading
    while (command.target_heading_deg < 0.0) command.target_heading_deg += 360.0;
    while (command.target_heading_deg >= 360.0) command.target_heading_deg -= 360.0;

    // Calculate bank angle for track following
    double track_error = command.track_angle_error_deg - intercept_angle;

    // LNAV allows more aggressive banking than basic heading mode
    const double max_bank_lnav = 30.0;
    const double bank_gain = 1.0; // 1 deg bank per deg track error

    command.target_bank_angle_deg = bank_gain * track_error;
    command.target_bank_angle_deg = std::max(-max_bank_lnav,
        std::min(max_bank_lnav, command.target_bank_angle_deg));

    // Calculate turn anticipation distance
    if (lateral_guidance.distance_to_waypoint_nm < 10.0 &&
        std::abs(command.target_bank_angle_deg) > 5.0) {
        // Turn anticipation based on ground speed and turn rate
        double ground_speed_nm_per_sec = current_state.airspeed / 3600.0;
        double turn_rate_deg_per_sec = 3.0; // Standard rate
        double turn_time_sec = std::abs(track_error) / turn_rate_deg_per_sec;
        command.turn_radius_nm = ground_speed_nm_per_sec * turn_time_sec / 2.0;
    }

    // Validate command
    command.validation_status = CommandValidationStatus::VALID;

    auto* prelimiter = getOrCreatePrelimiter();
    if (prelimiter && prelimiter->isEnabled()) {
        prelimiter->update(current_state);
        command = prelimiter->preLimitLateralCommand(command, current_state);
    }

    return command;
}

VerticalModeCommand DiscreteModeCommandGenerator::generateVNAVCommand(
    const AircraftState& current_state,
    const VerticalGuidanceCommand& vertical_guidance) {

    VerticalModeCommand command;
    command.source_mode = AutopilotMode::VNAV;
    command.command_type = ModeCommandType::PATH_COMMAND;
    command.priority = CommandPriority::NORMAL;
    command.timestamp = std::chrono::steady_clock::now();
    command.sequence_number = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            command.timestamp.time_since_epoch()).count());

    // Validate FMS guidance
    if (!vertical_guidance.guidance_valid) {
        command.validation_status = CommandValidationStatus::INVALID_CONFIGURATION;
        command.validation_message = "FMS vertical guidance invalid";
        return command;
    }

    // Use FMS-provided vertical guidance
    command.target_altitude_ft = vertical_guidance.target_altitude;
    command.target_vertical_speed_fpm = vertical_guidance.target_vertical_speed;
    command.altitude_error_ft = vertical_guidance.altitude_error_ft;
    command.vertical_deviation_ft = vertical_guidance.vertical_deviation_ft;
    command.top_of_descent_reached = vertical_guidance.top_of_descent_reached;

    // Calculate flight path angle from vertical speed and ground speed
    double ground_speed_fpm = current_state.airspeed * 101.269; // Convert knots to fpm
    if (ground_speed_fpm > 100.0) {
        command.target_flight_path_angle_deg =
            std::atan(command.target_vertical_speed_fpm / ground_speed_fpm) * 180.0 / M_PI;
    }

    // Energy management - calculate total energy error
    // Simplified: altitude error + speed error contribution
    double speed_error_energy = 0.0; // Would need speed target from FMS
    command.energy_error = command.altitude_error_ft + speed_error_energy;

    // Determine altitude capture armed status
    const double vnav_capture_threshold = 1500.0; // VNAV captures earlier
    command.altitude_capture_armed =
        std::abs(command.altitude_error_ft) < vnav_capture_threshold;

    // Calculate time to level off
    if (std::abs(command.target_vertical_speed_fpm) > 10.0) {
        command.time_to_level_off_sec =
            std::abs(command.altitude_error_ft) * 60.0 /
            std::abs(command.target_vertical_speed_fpm);
    }

    // Validate command
    command.validation_status = CommandValidationStatus::VALID;

    auto* prelimiter = getOrCreatePrelimiter();
    if (prelimiter && prelimiter->isEnabled()) {
        prelimiter->update(current_state);
        command = prelimiter->preLimitVerticalCommand(command, current_state);
    }

    return command;
}

ApproachModeCommand DiscreteModeCommandGenerator::generateApproachCommand(
    const AircraftState& current_state,
    const ApproachModeCommand& approach_data) {

    ApproachModeCommand command = approach_data; // Copy input data
    command.source_mode = AutopilotMode::APPROACH;
    command.command_type = ModeCommandType::APPROACH_SEQUENCE;
    command.priority = CommandPriority::HIGH; // Approach has high priority
    command.timestamp = std::chrono::steady_clock::now();
    command.sequence_number = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            command.timestamp.time_since_epoch()).count());

    // Validate approach configuration
    if (current_state.altitude > 10000.0) {
        command.validation_status = CommandValidationStatus::INVALID_CONFIGURATION;
        command.validation_message = "Altitude too high for approach mode";
        return command;
    }

    if (current_state.airspeed > 250.0) {
        command.validation_status = CommandValidationStatus::EXCEEDS_LIMITS;
        command.validation_message = "Airspeed exceeds approach limits";
        return command;
    }

    // Check decision height
    if (current_state.altitude <= command.decision_height_ft &&
        command.decision_height_ft > 0) {
        command.decision_height_reached = true;
        command.requires_pilot_confirmation = true;
    }

    // Validate approach deviations
    const double max_loc_deviation = 2.5; // dots
    const double max_gs_deviation = 2.0;  // dots

    if (std::abs(command.localizer_deviation_dots) > max_loc_deviation) {
        command.validation_status = CommandValidationStatus::EXCEEDS_LIMITS;
        command.validation_message = "Localizer deviation exceeds limits";
    } else if (std::abs(command.glideslope_deviation_dots) > max_gs_deviation) {
        command.validation_status = CommandValidationStatus::EXCEEDS_LIMITS;
        command.validation_message = "Glideslope deviation exceeds limits";
    } else {
        command.validation_status = CommandValidationStatus::VALID;
    }

    auto* prelimiter = getOrCreatePrelimiter();
    if (prelimiter && prelimiter->isEnabled()) {
        prelimiter->update(current_state);
        command = prelimiter->preLimitApproachCommand(command, current_state);
    }

    return command;
}

GoAroundCommand DiscreteModeCommandGenerator::generateGoAroundCommand(
    const AircraftState& current_state,
    GoAroundCommand::GoAroundPhase phase) {

    GoAroundCommand command;
    command.source_mode = AutopilotMode::GO_AROUND;
    command.command_type = ModeCommandType::GO_AROUND_SEQUENCE;
    command.priority = CommandPriority::CRITICAL; // Go-around is critical
    command.timestamp = std::chrono::steady_clock::now();
    command.sequence_number = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            command.timestamp.time_since_epoch()).count());
    command.current_phase = phase;

    // Phase-specific command generation
    switch (phase) {
        case GoAroundCommand::GoAroundPhase::INITIATION:
            command.target_pitch_deg = GO_AROUND_INITIAL_PITCH_DEG;
            command.target_speed_kts = current_state.airspeed + 10.0; // Increase speed
            command.phase_timer_sec = 5; // 5 seconds for initial rotation
            break;

        case GoAroundCommand::GoAroundPhase::ROTATION:
            command.target_pitch_deg = 12.5; // Sustained climb pitch
            command.target_speed_kts = current_state.airspeed + 20.0;
            command.phase_timer_sec = 10; // 10 seconds for rotation
            break;

        case GoAroundCommand::GoAroundPhase::ACCELERATION:
            command.target_pitch_deg = 10.0; // Reduce pitch for acceleration
            command.target_speed_kts = 150.0; // Target climb speed
            command.gear_retracted = true; // Gear should be up
            command.phase_timer_sec = 15; // 15 seconds for acceleration
            break;

        case GoAroundCommand::GoAroundPhase::CLIMB_OUT:
            command.target_pitch_deg = 7.5; // Normal climb pitch
            command.target_speed_kts = 160.0; // Climb speed
            command.safe_altitude_ft = current_state.altitude + 1000.0; // 1000ft above current
            command.gear_retracted = true;
            command.flaps_retracted = true; // Flaps up for climb
            command.phase_timer_sec = 0; // Continue until safe altitude
            break;
    }

    const auto reference = limitGoAroundReference(g_default_config, {command.target_pitch_deg});
    if (!reference.valid()) {
        command.validation_status = CommandValidationStatus::INVALID_CONFIGURATION;
        command.validation_message = "Invalid go around pitch reference";
        command.target_pitch_deg = 0.0;
        return command;
    }
    command.target_pitch_deg = reference.pitch_deg;
    command.validation_status = CommandValidationStatus::VALID;
    command.requires_pilot_confirmation = false; // GA is pilot initiated

    auto* prelimiter = getOrCreatePrelimiter();
    if (prelimiter && prelimiter->isEnabled()) {
        prelimiter->update(current_state);
        command = prelimiter->preLimitGoAroundCommand(command, current_state);
        command.target_pitch_deg = std::min(command.target_pitch_deg, reference.pitch_deg);
    }

    return command;
}

VerticalModeCommand DiscreteModeCommandGenerator::generateVerticalSpeedCommand(
    const AircraftState& current_state,
    double target_vs) {

    VerticalModeCommand command;
    command.source_mode = AutopilotMode::CLIMB; // or DESCENT based on VS sign
    command.command_type = ModeCommandType::VERTICAL_SPEED_COMMAND;
    command.priority = CommandPriority::NORMAL;
    command.timestamp = std::chrono::steady_clock::now();
    command.sequence_number = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            command.timestamp.time_since_epoch()).count());

    // Set vertical speed target
    command.target_vertical_speed_fpm = target_vs;

    // Calculate corresponding flight path angle
    double ground_speed_fpm = current_state.airspeed * 101.269;
    if (ground_speed_fpm > 100.0) {
        command.target_flight_path_angle_deg =
            std::atan(target_vs / ground_speed_fpm) * 180.0 / M_PI;
    }

    // Validate vertical speed limits
    const double max_climb_vs = 2500.0; // Max climb rate
    const double max_descent_vs = -3000.0; // Max descent rate

    if (target_vs > max_climb_vs) {
        command.validation_status = CommandValidationStatus::EXCEEDS_LIMITS;
        command.validation_message = "Vertical speed exceeds climb limit";
        command.target_vertical_speed_fpm = max_climb_vs;
    } else if (target_vs < max_descent_vs) {
        command.validation_status = CommandValidationStatus::EXCEEDS_LIMITS;
        command.validation_message = "Vertical speed exceeds descent limit";
        command.target_vertical_speed_fpm = max_descent_vs;
    } else {
        command.validation_status = CommandValidationStatus::VALID;
    }

    // Check altitude constraints
    if (current_state.altitude < 500.0 && target_vs < 0) {
        command.validation_status = CommandValidationStatus::INVALID_CONFIGURATION;
        command.validation_message = "Too low for descent";
    }

    auto* prelimiter = getOrCreatePrelimiter();
    if (prelimiter && prelimiter->isEnabled()) {
        prelimiter->update(current_state);
        command = prelimiter->preLimitVerticalCommand(command, current_state);
    }

    return command;
}

VerticalModeCommand DiscreteModeCommandGenerator::generateFPACommand(
    const AircraftState& current_state,
    double target_fpa) {

    VerticalModeCommand command;
    command.source_mode = AutopilotMode::CLIMB; // or DESCENT based on FPA sign
    command.command_type = ModeCommandType::FLIGHT_PATH_ANGLE;
    command.priority = CommandPriority::NORMAL;
    command.timestamp = std::chrono::steady_clock::now();
    command.sequence_number = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            command.timestamp.time_since_epoch()).count());

    // Set flight path angle target
    command.target_flight_path_angle_deg = target_fpa;

    // Calculate corresponding vertical speed
    double ground_speed_fpm = current_state.airspeed * 101.269;
    command.target_vertical_speed_fpm =
        ground_speed_fpm * std::tan(target_fpa * M_PI / 180.0);

    // Validate FPA limits
    const double max_climb_fpa = 10.0; // Max climb angle
    const double max_descent_fpa = -6.0; // Max descent angle

    if (target_fpa > max_climb_fpa) {
        command.validation_status = CommandValidationStatus::EXCEEDS_LIMITS;
        command.validation_message = "Flight path angle exceeds climb limit";
        command.target_flight_path_angle_deg = max_climb_fpa;
    } else if (target_fpa < max_descent_fpa) {
        command.validation_status = CommandValidationStatus::EXCEEDS_LIMITS;
        command.validation_message = "Flight path angle exceeds descent limit";
        command.target_flight_path_angle_deg = max_descent_fpa;
    } else {
        command.validation_status = CommandValidationStatus::VALID;
    }

    auto* prelimiter = getOrCreatePrelimiter();
    if (prelimiter && prelimiter->isEnabled()) {
        prelimiter->update(current_state);
        command = prelimiter->preLimitVerticalCommand(command, current_state);
    }

    return command;
}

SpeedModeCommand DiscreteModeCommandGenerator::generateSpeedCommand(
    const AircraftState& current_state,
    double target_speed,
    bool use_mach) {

    SpeedModeCommand command;
    command.source_mode = AutopilotMode::ALTITUDE_HOLD; // Speed often coupled with alt
    command.command_type = ModeCommandType::SPEED_COMMAND;
    command.priority = CommandPriority::NORMAL;
    command.timestamp = std::chrono::steady_clock::now();
    command.sequence_number = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            command.timestamp.time_since_epoch()).count());

    command.mach_mode_active = use_mach;

    if (use_mach) {
        command.target_mach_number = target_speed;
        // Convert to IAS for error calculation (simplified using sea level approximation)
        // Actual conversion would use pressure altitude from air data computer
        command.target_airspeed_kts = target_speed * 661.0;
    } else {
        command.target_airspeed_kts = target_speed;
    }

    command.speed_error_kts = command.target_airspeed_kts - current_state.airspeed;

    // Set safe speed limits based on aircraft configuration
    // These would come from aircraft performance data
    command.min_safe_speed_kts = 120.0; // Simplified minimum speed
    command.max_safe_speed_kts = 350.0; // Simplified maximum speed

    // Adjust for altitude (simplified)
    if (current_state.altitude > 28000.0) {
        command.max_safe_speed_kts = 290.0; // Reduce for high altitude
    }

    // Check speed protection
    if (current_state.airspeed < command.min_safe_speed_kts + 10.0 ||
        current_state.airspeed > command.max_safe_speed_kts - 10.0) {
        command.speed_protection_active = true;
    }

    // Validate speed command
    if (target_speed < command.min_safe_speed_kts) {
        command.validation_status = CommandValidationStatus::EXCEEDS_LIMITS;
        command.validation_message = "Target speed below minimum safe speed";
    } else if (target_speed > command.max_safe_speed_kts) {
        command.validation_status = CommandValidationStatus::EXCEEDS_LIMITS;
        command.validation_message = "Target speed above maximum safe speed";
    } else {
        command.validation_status = CommandValidationStatus::VALID;
    }

    auto* prelimiter = getOrCreatePrelimiter();
    if (prelimiter && prelimiter->isEnabled()) {
        prelimiter->update(current_state);
        command = prelimiter->preLimitSpeedCommand(command, current_state);
    }

    return command;
}

template<typename CommandType>
CommandValidationStatus DiscreteModeCommandGenerator::validateCommand(
    const CommandType& command,
    const AircraftState& current_state) {

    // Generic validation logic
    // Check basic flight envelope constraints

    if (current_state.airspeed < 60.0) {
        return CommandValidationStatus::INVALID_CONFIGURATION;
    }

    if (std::abs(current_state.attitude.roll) > 60.0 ||
        std::abs(current_state.attitude.pitch) > 30.0) {
        return CommandValidationStatus::EXCEEDS_LIMITS;
    }

    // Command-specific validation would go here

    return command.validation_status;
}

std::vector<ModeCommandBase*> DiscreteModeCommandGenerator::resolveCommandConflicts(
    const std::vector<ModeCommandBase*>& commands) {

    std::vector<ModeCommandBase*> resolved_commands;

    // Sort by priority
    std::vector<ModeCommandBase*> sorted_commands = commands;
    std::sort(sorted_commands.begin(), sorted_commands.end(),
        [](const ModeCommandBase* a, const ModeCommandBase* b) {
            return a->priority < b->priority;
        });

    // Check for conflicts between commands
    for (const auto& cmd : sorted_commands) {
        bool has_conflict = false;

        // Check against already accepted commands
        for (const auto& accepted : resolved_commands) {
            // Lateral conflicts
            if (cmd->command_type == ModeCommandType::HEADING_COMMAND &&
                accepted->command_type == ModeCommandType::TRACK_COMMAND) {
                has_conflict = true;
                break;
            }

            // Vertical conflicts
            if ((cmd->command_type == ModeCommandType::ALTITUDE_COMMAND ||
                 cmd->command_type == ModeCommandType::VERTICAL_SPEED_COMMAND) &&
                (accepted->command_type == ModeCommandType::ALTITUDE_COMMAND ||
                 accepted->command_type == ModeCommandType::VERTICAL_SPEED_COMMAND)) {
                has_conflict = true;
                break;
            }
        }

        if (!has_conflict) {
            resolved_commands.push_back(cmd);
        }
    }

    return resolved_commands;
}

// Explicit template instantiations
template CommandValidationStatus DiscreteModeCommandGenerator::validateCommand<LateralModeCommand>(
    const LateralModeCommand& command, const AircraftState& current_state);
template CommandValidationStatus DiscreteModeCommandGenerator::validateCommand<VerticalModeCommand>(
    const VerticalModeCommand& command, const AircraftState& current_state);
template CommandValidationStatus DiscreteModeCommandGenerator::validateCommand<SpeedModeCommand>(
    const SpeedModeCommand& command, const AircraftState& current_state);
template CommandValidationStatus DiscreteModeCommandGenerator::validateCommand<ApproachModeCommand>(
    const ApproachModeCommand& command, const AircraftState& current_state);
template CommandValidationStatus DiscreteModeCommandGenerator::validateCommand<GoAroundCommand>(
    const GoAroundCommand& command, const AircraftState& current_state);

} // namespace ap
