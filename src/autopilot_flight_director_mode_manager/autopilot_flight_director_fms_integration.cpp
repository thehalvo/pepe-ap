#include "autopilot_flight_director.h"
#include "fms_interface.h"
#include "navigation_database.h"
#include "mode_command_structure.h"
#include "timing_validation.h"
#include <iostream>

namespace ap {

StatusCode AutopilotFlightDirector::initializeFMSIntegration(
    std::shared_ptr<FMSInterface> fms_interface,
    std::shared_ptr<NavigationDatabase> nav_database) {

    std::lock_guard<std::mutex> lock(mutex_);

    // Create FMS integration manager
    fms_integration_ = std::make_shared<FMSAutopilotIntegration>(fms_interface, nav_database);

    // Initialize FMS integration
    StatusCode init_result = fms_integration_->initialize();
    if (init_result != StatusCode::OK) {
        std::cerr << "Failed to initialize FMS integration: "
                  << static_cast<int>(init_result) << std::endl;
        return init_result;
    }

    // Add LNAV/VNAV modes to valid transitions
    // From NONE to FMS modes
    valid_transitions_.push_back({AutopilotMode::NONE, AutopilotMode::LNAV, true,
        "Direct engagement of lateral navigation", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::NONE, AutopilotMode::VNAV, true,
        "Direct engagement of vertical navigation", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::NONE, AutopilotMode::LNAV_VNAV, true,
        "Direct engagement of coupled LNAV/VNAV", FlightPhase::CRUISE});

    // From basic modes to FMS modes
    valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD, AutopilotMode::LNAV, true,
        "Add lateral navigation", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::HEADING_HOLD, AutopilotMode::VNAV, true,
        "Add vertical navigation", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD, AutopilotMode::VNAV, true,
        "Switch to VNAV", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::HEADING_HOLD, AutopilotMode::LNAV, true,
        "Switch to LNAV", FlightPhase::CRUISE});

    // Between FMS modes
    valid_transitions_.push_back({AutopilotMode::LNAV, AutopilotMode::LNAV_VNAV, true,
        "Add VNAV to LNAV", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::VNAV, AutopilotMode::LNAV_VNAV, true,
        "Add LNAV to VNAV", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::LNAV_VNAV, AutopilotMode::LNAV, true,
        "Remove VNAV", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::LNAV_VNAV, AutopilotMode::VNAV, true,
        "Remove LNAV", FlightPhase::CRUISE});

    // FMS approach modes
    valid_transitions_.push_back({AutopilotMode::LNAV, AutopilotMode::APPROACH_LNAV, true,
        "Transition to LNAV approach", FlightPhase::APPROACH});
    valid_transitions_.push_back({AutopilotMode::VNAV, AutopilotMode::APPROACH_VNAV, true,
        "Transition to VNAV approach", FlightPhase::APPROACH});
    valid_transitions_.push_back({AutopilotMode::APPROACH_LNAV, AutopilotMode::GO_AROUND, true,
        "Go-around from approach", FlightPhase::EMERGENCY});
    valid_transitions_.push_back({AutopilotMode::APPROACH_VNAV, AutopilotMode::GO_AROUND, true,
        "Go-around from approach", FlightPhase::EMERGENCY});

    // Initialize armed modes for FMS
    armed_modes_[AutopilotMode::LNAV] = false;
    armed_modes_[AutopilotMode::VNAV] = false;
    armed_modes_[AutopilotMode::LNAV_VNAV] = false;
    armed_modes_[AutopilotMode::APPROACH_LNAV] = false;
    armed_modes_[AutopilotMode::APPROACH_VNAV] = false;

    // Initialize mode targets for FMS modes
    mode_targets_[AutopilotMode::LNAV] = 0.0;      // Target track/heading
    mode_targets_[AutopilotMode::VNAV] = 0.0;      // Target altitude/VS
    mode_targets_[AutopilotMode::LNAV_VNAV] = 0.0; // Combined target
    mode_targets_[AutopilotMode::APPROACH_LNAV] = 0.0; // Approach course
    mode_targets_[AutopilotMode::APPROACH_VNAV] = 0.0; // Approach altitude

    // Initialize mode annunciations for FMS modes
    ModeAnnunciation lnav_annunciation;
    lnav_annunciation.mode = AutopilotMode::LNAV;
    lnav_annunciation.active = false;
    lnav_annunciation.armed = false;
    lnav_annunciation.type = AnnunciationType::VISUAL_DISPLAY;
    lnav_annunciation.priority = AnnunciationPriority::STATUS;
    mode_annunciations_[AutopilotMode::LNAV] = lnav_annunciation;

    ModeAnnunciation vnav_annunciation;
    vnav_annunciation.mode = AutopilotMode::VNAV;
    vnav_annunciation.active = false;
    vnav_annunciation.armed = false;
    vnav_annunciation.type = AnnunciationType::VISUAL_DISPLAY;
    vnav_annunciation.priority = AnnunciationPriority::STATUS;
    mode_annunciations_[AutopilotMode::VNAV] = vnav_annunciation;

    ModeAnnunciation lnav_vnav_annunciation;
    lnav_vnav_annunciation.mode = AutopilotMode::LNAV_VNAV;
    lnav_vnav_annunciation.active = false;
    lnav_vnav_annunciation.armed = false;
    lnav_vnav_annunciation.type = AnnunciationType::VISUAL_DISPLAY;
    lnav_vnav_annunciation.priority = AnnunciationPriority::STATUS;
    mode_annunciations_[AutopilotMode::LNAV_VNAV] = lnav_vnav_annunciation;

    // Update phase-mode matrix for FMS modes
    phase_mode_matrix_[FlightPhase::CLIMB].push_back(AutopilotMode::LNAV);
    phase_mode_matrix_[FlightPhase::CLIMB].push_back(AutopilotMode::VNAV);
    phase_mode_matrix_[FlightPhase::CLIMB].push_back(AutopilotMode::LNAV_VNAV);

    phase_mode_matrix_[FlightPhase::CRUISE].push_back(AutopilotMode::LNAV);
    phase_mode_matrix_[FlightPhase::CRUISE].push_back(AutopilotMode::VNAV);
    phase_mode_matrix_[FlightPhase::CRUISE].push_back(AutopilotMode::LNAV_VNAV);

    phase_mode_matrix_[FlightPhase::DESCENT].push_back(AutopilotMode::LNAV);
    phase_mode_matrix_[FlightPhase::DESCENT].push_back(AutopilotMode::VNAV);
    phase_mode_matrix_[FlightPhase::DESCENT].push_back(AutopilotMode::LNAV_VNAV);

    phase_mode_matrix_[FlightPhase::APPROACH].push_back(AutopilotMode::APPROACH_LNAV);
    phase_mode_matrix_[FlightPhase::APPROACH].push_back(AutopilotMode::APPROACH_VNAV);

    return StatusCode::OK;
}

StatusCode AutopilotFlightDirector::updateFMSGuidance(const AircraftState& state) {
    // Start timing validation for FMS update per DO-178C requirements
    VALIDATE_FCC_TIMING("AutopilotFlightDirector", "updateFMSGuidance");
    auto timingValidator = TimingValidation::getInstance().createValidator(
        "AutopilotFlightDirector", "updateFMSGuidance");

    std::lock_guard<std::mutex> lock(mutex_);

    if (!fms_integration_) {
        return StatusCode::INVALID_STATE;
    }

    auto start_time = std::chrono::steady_clock::now();
    timingValidator.recordPhase("fms_update_start");

    // Update FMS guidance
    StatusCode update_result = fms_integration_->updateGuidance(state, *this);
    timingValidator.recordPhase("fms_guidance_computed");

    if (update_result != StatusCode::OK) {
        return update_result;
    }

    // Process FMS mode-specific logic
    switch (active_mode_) {
        case AutopilotMode::LNAV: {
            // Get FMS lateral guidance
            auto nav_metrics = fms_integration_->getNavigationPerformance();

            // Check cross-track error for alerting
            if (std::abs(nav_metrics.cross_track_error_nm) > 0.3) {
                triggerCustomAutopilotAlert("LNAV cross-track deviation",
                                          AuralAlertPriority::CAUTION);
            }

            // Check waypoint approach for alerting
            if (nav_metrics.distance_to_waypoint_nm < 2.0 &&
                nav_metrics.distance_to_waypoint_nm > 0) {
                triggerWaypointAlert("Approaching waypoint");
            }

            timingValidator.recordPhase("lnav_processing_complete");
            break;
        }

        case AutopilotMode::VNAV: {
            // Get FMS vertical guidance
            auto nav_metrics = fms_integration_->getNavigationPerformance();

            // Check vertical deviation for alerting
            if (std::abs(nav_metrics.vertical_deviation_ft) > 100.0) {
                triggerCustomAutopilotAlert("VNAV altitude deviation",
                                          AuralAlertPriority::CAUTION);
            }

            // Check for altitude constraints
            double current_altitude = state.altitude;
            double target_altitude = mode_targets_[AutopilotMode::VNAV];
            bool approaching = std::abs(current_altitude - target_altitude) < 1000.0;

            if (approaching) {
                triggerAltitudeAlert(current_altitude, target_altitude, true);
            }

            timingValidator.recordPhase("vnav_processing_complete");
            break;
        }

        case AutopilotMode::LNAV_VNAV: {
            // Process both lateral and vertical guidance
            auto nav_metrics = fms_integration_->getNavigationPerformance();

            // Combined monitoring
            if (!nav_metrics.rnp_containment_assured) {
                triggerCustomAutopilotAlert("RNP containment lost",
                                          AuralAlertPriority::WARNING);
            }

            timingValidator.recordPhase("lnav_vnav_processing_complete");
            break;
        }

        case AutopilotMode::APPROACH_LNAV:
        case AutopilotMode::APPROACH_VNAV: {
            // Special handling for approach modes
            auto nav_metrics = fms_integration_->getNavigationPerformance();

            // Enhanced monitoring during approach
            if (state.altitude < 500.0) {
                if (std::abs(nav_metrics.cross_track_error_nm) > 0.1) {
                    triggerCustomAutopilotAlert("Approach deviation",
                                              AuralAlertPriority::CRITICAL);
                }
            }

            timingValidator.recordPhase("approach_processing_complete");
            break;
        }

        default:
            // Non-FMS modes don't need FMS update
            break;
    }

    // Update timing metrics
    auto update_time = std::chrono::steady_clock::now() - start_time;
    double update_time_ms = std::chrono::duration<double, std::milli>(update_time).count();
    timing_metrics_["fms_update_time_ms"] = update_time_ms;

    timingValidator.recordMetric("fms_update_time_ms", update_time_ms);
    timingValidator.recordPhase("fms_update_complete");

    // Validate timing compliance
    const double MAX_FMS_UPDATE_TIME_MS = 50.0; // FMS updates should complete within 50ms
    if (update_time_ms > MAX_FMS_UPDATE_TIME_MS) {
        std::cerr << "WARNING: FMS update time violation: " << update_time_ms
                  << "ms exceeds " << MAX_FMS_UPDATE_TIME_MS << "ms limit" << std::endl;
    }

    return StatusCode::OK;
}

FMSDataValidity AutopilotFlightDirector::getFMSStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!fms_integration_) {
        return FMSDataValidity::INVALID;
    }

    return fms_integration_->getFMSDataValidity();
}

NavigationPerformanceMetrics AutopilotFlightDirector::getNavigationPerformance() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!fms_integration_) {
        NavigationPerformanceMetrics empty_metrics{};
        return empty_metrics;
    }

    return fms_integration_->getNavigationPerformance();
}

// ModeLogic implementation for FMS modes

ControlCommands ModeLogic::generateLNAVCommands(const AircraftState& state, double target_heading) {
    ControlCommands commands;
    commands.pilot_input_active = false;

    // LNAV uses more sophisticated control than basic heading hold
    // It tracks a ground track rather than magnetic heading

    // Calculate heading error
    double heading_error = target_heading - state.attitude.yaw;

    // Normalize to -180 to +180
    while (heading_error > 180.0) heading_error -= 360.0;
    while (heading_error < -180.0) heading_error += 360.0;

    // LNAV allows more aggressive banking for track capture
    const double kp_heading = 1.2;  // More aggressive than heading hold
    const double max_bank = 30.0;   // LNAV allows 30 degrees bank

    // Calculate desired bank angle with ground speed compensation
    double ground_speed_factor = std::min(1.5, state.airspeed / 100.0);
    double desired_bank = kp_heading * heading_error * ground_speed_factor;

    // Apply bank angle limits
    desired_bank = std::max(-max_bank, std::min(max_bank, desired_bank));

    // Generate aileron command
    const double kp_aileron = 0.5;
    commands.aileron = kp_aileron * (desired_bank - state.attitude.roll);

    // LNAV maintains current pitch/altitude
    commands.elevator = 0.0;

    // No rudder input for coordinated turn
    commands.rudder = 0.0;

    // No throttle change
    commands.throttle = state.throttle_position;

    return commands;
}

ControlCommands ModeLogic::generateVNAVCommands(const AircraftState& state, double target_altitude) {
    ControlCommands commands;
    commands.pilot_input_active = false;

    // VNAV uses energy management principles
    double altitude_error = target_altitude - state.altitude;

    // Check if we should be in vertical speed mode or altitude capture
    bool altitude_capture_mode = std::abs(altitude_error) < 1000.0;

    if (altitude_capture_mode) {
        // Smooth altitude capture
        const double capture_gain = 0.01;
        double target_vs = altitude_error * capture_gain * 60.0; // Convert to fpm

        // Limit capture rate
        target_vs = std::max(-500.0, std::min(500.0, target_vs));

        // Convert to pitch command
        double vs_error = target_vs - state.vertical_speed;
        const double kp_vs = 0.005;
        commands.elevator = kp_vs * vs_error;
    } else {
        // Path mode - maintain optimal climb/descent rate
        double target_vs = (altitude_error > 0) ? 1500.0 : -1500.0; // fpm

        double vs_error = target_vs - state.vertical_speed;
        const double kp_vs = 0.003;
        commands.elevator = kp_vs * vs_error;

        // Energy management - adjust throttle for climbs/descents
        if (altitude_error > 0) {
            // Climbing - increase throttle
            commands.throttle = 0.85;
        } else {
            // Descending - reduce throttle for idle descent
            commands.throttle = 0.15;
        }
    }

    // VNAV maintains wings level
    commands.aileron = -0.2 * state.attitude.roll;
    commands.rudder = 0.0;

    return commands;
}

ControlCommands ModeLogic::generateLNAVVNAVCommands(const AircraftState& state, double target_value) {
    // Combined LNAV/VNAV uses both lateral and vertical guidance
    // For simplicity, we'll blend the individual mode commands

    // Get LNAV commands for lateral control
    ControlCommands lnav_commands = generateLNAVCommands(state, target_value);

    // Get VNAV commands for vertical control
    ControlCommands vnav_commands = generateVNAVCommands(state,
        aircraft_config_.cruise_altitude); // Use cruise altitude as default

    // Combine commands
    ControlCommands commands;
    commands.pilot_input_active = false;
    commands.aileron = lnav_commands.aileron;
    commands.elevator = vnav_commands.elevator;
    commands.rudder = 0.0;
    commands.throttle = vnav_commands.throttle;

    return commands;
}

ControlCommands ModeLogic::generateApproachLNAVCommands(const AircraftState& state,
                                                       double target_heading) {
    // Approach LNAV is more precise than cruise LNAV
    ControlCommands commands;
    commands.pilot_input_active = false;

    // Calculate heading error
    double heading_error = target_heading - state.attitude.yaw;

    // Normalize to -180 to +180
    while (heading_error > 180.0) heading_error -= 360.0;
    while (heading_error < -180.0) heading_error += 360.0;

    // More precise control for approach
    const double kp_heading = 1.5;  // Higher gain for approach
    const double max_bank = 25.0;   // Slightly reduced max bank for approach

    double desired_bank = kp_heading * heading_error;

    // Apply bank angle limits
    desired_bank = std::max(-max_bank, std::min(max_bank, desired_bank));

    // Generate aileron command with damping
    const double kp_aileron = 0.4;
    const double kd_aileron = 0.1;
    commands.aileron = kp_aileron * (desired_bank - state.attitude.roll) -
                      kd_aileron * state.angular_velocity.x;

    // Maintain approach pitch attitude
    const double approach_pitch = 2.5; // Slight nose up
    commands.elevator = 0.3 * (approach_pitch - state.attitude.pitch);

    // Coordinated turn
    commands.rudder = 0.0;

    // Approach power setting
    commands.throttle = 0.4; // Typical approach power

    return commands;
}

ControlCommands ModeLogic::generateApproachVNAVCommands(const AircraftState& state,
                                                       double target_altitude) {
    // Approach VNAV follows glideslope or VNAV path
    ControlCommands commands;
    commands.pilot_input_active = false;

    // Calculate altitude error
    double altitude_error = target_altitude - state.altitude;

    // Approach uses tighter altitude control
    const double approach_capture_threshold = 500.0; // Start capture earlier
    bool altitude_capture_mode = std::abs(altitude_error) < approach_capture_threshold;

    if (altitude_capture_mode) {
        // Precise altitude capture for approach
        const double capture_gain = 0.02; // More aggressive capture
        double target_vs = altitude_error * capture_gain * 60.0;

        // Tighter VS limits for approach
        target_vs = std::max(-700.0, std::min(300.0, target_vs));

        double vs_error = target_vs - state.vertical_speed;
        const double kp_vs = 0.008;
        commands.elevator = kp_vs * vs_error;
    } else {
        // Standard 3-degree glideslope
        // VS = Ground Speed * tan(3 degrees) * 101.3
        double ground_speed = state.airspeed; // Simplified
        double target_vs = -ground_speed * 0.0524 * 101.3; // 3-degree descent

        double vs_error = target_vs - state.vertical_speed;
        const double kp_vs = 0.005;
        commands.elevator = kp_vs * vs_error;
    }

    // Maintain wings level on approach
    commands.aileron = -0.3 * state.attitude.roll;
    commands.rudder = 0.0;

    // Approach power management
    if (state.vertical_speed < -800.0) {
        // Add power if descending too fast
        commands.throttle = 0.5;
    } else {
        commands.throttle = 0.4; // Normal approach power
    }

    return commands;
}

} // namespace ap