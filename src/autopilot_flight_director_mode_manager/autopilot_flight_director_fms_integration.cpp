#include "autopilot_flight_director.h"
#include "afd_arinc653_partition_adapter.h"
#include "aircraft_state_publisher.h"
#include "fms_interface.h"
#include "navigation_database.h"
#include "mode_command_structure.h"
#include "timing_validation.h"
#include <iostream>
#include <limits>

namespace ap {

StatusCode AutopilotFlightDirector::initializeFMSIntegration(
    std::shared_ptr<FMSInterface> fms_interface,
    std::shared_ptr<NavigationDatabaseManager> nav_database) {

    std::lock_guard<std::mutex> lock(mutex_);

    // Different providers can reuse the same plan revision and leg numbers.
    approach_capture_monitor_.reset();
    invalidateApproachCaptureUnlocked();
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
    valid_transitions_.push_back({AutopilotMode::NONE, AutopilotMode::NAVIGATION, true,
        "Direct engagement of navigation", FlightPhase::CRUISE});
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
    valid_transitions_.push_back({AutopilotMode::HEADING_HOLD, AutopilotMode::NAVIGATION, true,
        "Switch to navigation", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD, AutopilotMode::NAVIGATION, true,
        "Switch to navigation", FlightPhase::CRUISE});

    valid_transitions_.push_back({AutopilotMode::CLIMB, AutopilotMode::LNAV, true,
        "Add lateral navigation during climb", FlightPhase::CLIMB});
    valid_transitions_.push_back({AutopilotMode::CLIMB, AutopilotMode::VNAV, true,
        "Switch to vertical navigation during climb", FlightPhase::CLIMB});
    valid_transitions_.push_back({AutopilotMode::CLIMB, AutopilotMode::LNAV_VNAV, true,
        "Engage coupled navigation during climb", FlightPhase::CLIMB});
    valid_transitions_.push_back({AutopilotMode::DESCENT, AutopilotMode::LNAV, true,
        "Add lateral navigation during descent", FlightPhase::DESCENT});
    valid_transitions_.push_back({AutopilotMode::DESCENT, AutopilotMode::VNAV, true,
        "Switch to vertical navigation during descent", FlightPhase::DESCENT});
    valid_transitions_.push_back({AutopilotMode::DESCENT, AutopilotMode::LNAV_VNAV, true,
        "Engage coupled navigation during descent", FlightPhase::DESCENT});

    // Between FMS modes
    valid_transitions_.push_back({AutopilotMode::LNAV, AutopilotMode::LNAV_VNAV, true,
        "Add VNAV to LNAV", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::VNAV, AutopilotMode::LNAV_VNAV, true,
        "Add LNAV to VNAV", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::LNAV_VNAV, AutopilotMode::LNAV, true,
        "Remove VNAV", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::LNAV_VNAV, AutopilotMode::VNAV, true,
        "Remove LNAV", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::VNAV, AutopilotMode::LNAV, true,
        "Add lateral navigation", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::LNAV, AutopilotMode::NAVIGATION, true,
        "Continue with navigation", FlightPhase::CRUISE});
    valid_transitions_.push_back({AutopilotMode::NAVIGATION, AutopilotMode::LNAV, true,
        "Continue with lateral navigation", FlightPhase::CRUISE});

    for (const FlightPhase phase : {
             FlightPhase::INITIAL_CLIMB,
             FlightPhase::CLIMB,
             FlightPhase::DESCENT}) {
        valid_transitions_.push_back({AutopilotMode::NONE,
            AutopilotMode::NAVIGATION, true,
            "Direct engagement of navigation", phase});
        valid_transitions_.push_back({AutopilotMode::NONE,
            AutopilotMode::LNAV, true,
            "Direct engagement of lateral navigation", phase});
        valid_transitions_.push_back({AutopilotMode::NONE,
            AutopilotMode::VNAV, true,
            "Direct engagement of vertical navigation", phase});
        valid_transitions_.push_back({AutopilotMode::NONE,
            AutopilotMode::LNAV_VNAV, true,
            "Direct engagement of coupled navigation", phase});
        valid_transitions_.push_back({AutopilotMode::HEADING_HOLD,
            AutopilotMode::NAVIGATION, true,
            "Switch to navigation", phase});
        valid_transitions_.push_back({AutopilotMode::HEADING_HOLD,
            AutopilotMode::LNAV, true,
            "Switch to lateral navigation", phase});
        valid_transitions_.push_back({AutopilotMode::HEADING_HOLD,
            AutopilotMode::VNAV, true,
            "Add vertical navigation", phase});
        valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::NAVIGATION, true,
            "Switch to navigation", phase});
        valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::LNAV, true,
            "Add lateral navigation", phase});
        valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::VNAV, true,
            "Switch to vertical navigation", phase});
    }

    for (const FlightPhase phase : {
             FlightPhase::INITIAL_CLIMB,
             FlightPhase::CLIMB,
             FlightPhase::CRUISE,
             FlightPhase::DESCENT}) {
        valid_transitions_.push_back({AutopilotMode::LNAV,
            AutopilotMode::LNAV_VNAV, true,
            "Add vertical navigation", phase});
        valid_transitions_.push_back({AutopilotMode::VNAV,
            AutopilotMode::LNAV_VNAV, true,
            "Add lateral navigation", phase});
        valid_transitions_.push_back({AutopilotMode::VNAV,
            AutopilotMode::LNAV, true,
            "Add lateral navigation", phase});
        valid_transitions_.push_back({AutopilotMode::LNAV_VNAV,
            AutopilotMode::LNAV, true,
            "Remove vertical navigation", phase});
        valid_transitions_.push_back({AutopilotMode::LNAV_VNAV,
            AutopilotMode::VNAV, true,
            "Remove lateral navigation", phase});
        valid_transitions_.push_back({AutopilotMode::LNAV,
            AutopilotMode::NAVIGATION, true,
            "Continue with navigation", phase});
        valid_transitions_.push_back({AutopilotMode::NAVIGATION,
            AutopilotMode::LNAV, true,
            "Continue with lateral navigation", phase});
    }

    for (const FlightPhase phase : {
             FlightPhase::INITIAL_CLIMB,
             FlightPhase::CLIMB,
             FlightPhase::CRUISE,
             FlightPhase::DESCENT}) {
        valid_transitions_.push_back({AutopilotMode::NAVIGATION,
            AutopilotMode::HEADING_HOLD, true,
            "Revert navigation to heading hold", phase});
        valid_transitions_.push_back({AutopilotMode::LNAV,
            AutopilotMode::HEADING_HOLD, true,
            "Revert lateral navigation to heading hold", phase});
    }

    for (const FlightPhase phase : {
             FlightPhase::CLIMB,
             FlightPhase::CRUISE,
             FlightPhase::DESCENT}) {
        valid_transitions_.push_back({AutopilotMode::VNAV,
            AutopilotMode::ALTITUDE_HOLD, true,
            "Revert vertical navigation to altitude hold", phase});
        valid_transitions_.push_back({AutopilotMode::LNAV_VNAV,
            AutopilotMode::ALTITUDE_HOLD, true,
            "Revert coupled navigation to altitude hold", phase});
        valid_transitions_.push_back({AutopilotMode::LNAV_VNAV,
            AutopilotMode::LNAV, true,
            "Revert coupled navigation to lateral navigation", phase});
        valid_transitions_.push_back({AutopilotMode::LNAV_VNAV,
            AutopilotMode::VNAV, true,
            "Revert coupled navigation to vertical navigation", phase});
    }

    // FMS approach modes
    valid_transitions_.push_back({AutopilotMode::LNAV, AutopilotMode::APPROACH_LNAV, true,
        "Transition to LNAV approach", FlightPhase::APPROACH});
    valid_transitions_.push_back({AutopilotMode::VNAV, AutopilotMode::APPROACH_VNAV, true,
        "Transition to VNAV approach", FlightPhase::APPROACH});
    valid_transitions_.push_back({AutopilotMode::APPROACH_LNAV, AutopilotMode::GO_AROUND, true,
        "Go-around from approach", FlightPhase::EMERGENCY});
    valid_transitions_.push_back({AutopilotMode::APPROACH_VNAV, AutopilotMode::GO_AROUND, true,
        "Go-around from approach", FlightPhase::EMERGENCY});
    valid_transitions_.push_back({AutopilotMode::LNAV_VNAV, AutopilotMode::APPROACH_VNAV, true,
        "Transition to coupled approach guidance", FlightPhase::APPROACH});
    valid_transitions_.push_back({AutopilotMode::APPROACH_LNAV,
        AutopilotMode::APPROACH_VNAV, true,
        "Add vertical approach guidance", FlightPhase::APPROACH});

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

    for (const auto mode : {AutopilotMode::LNAV, AutopilotMode::VNAV,
                            AutopilotMode::LNAV_VNAV, AutopilotMode::APPROACH_LNAV,
                            AutopilotMode::APPROACH_VNAV}) {
        mode_annunciations_[mode].mode = mode;
    }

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
    return executeScheduledPartitioned(
        PartitionPrivilege::SAFETY_MONITOR,
        AFDPartitionType::FMS_INTERFACE,
        "fms_guidance_ingress",
        [this, &state] {
            AircraftState accepted_state = state;
            if (!AircraftStatePublisher::isFreshForControl(state)) {
                return StatusCode::ERROR_TIMING_VIOLATION;
            }

            std::unique_lock<std::mutex> lock(mutex_);
            if (scheduler_state_source_) {
                if (!refreshScheduledState(lock) ||
                    validateScheduledStateUnlocked() != StatusCode::OK) {
                    return StatusCode::ERROR_INVALID_STATE;
                }
                const auto& published = scheduler_aircraft_state_;
                if (state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
                    state.origin != published.origin ||
                    state.timestamp != published.timestamp ||
                    state.oldest_contributing_sample !=
                        published.oldest_contributing_sample) {
                    return StatusCode::ERROR_INVALID_STATE;
                }
                accepted_state = published;
            }
            lock.unlock();
            return updateFMSGuidanceBody(accepted_state);
        });
}

StatusCode AutopilotFlightDirector::updateFMSGuidanceBody(const AircraftState& state) {
    if (!AircraftStatePublisher::isFreshForControl(state)) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    VALIDATE_FCC_TIMING("AutopilotFlightDirector", "updateFMSGuidance");
    auto timingValidator = TimingValidation::getInstance().createValidator(
        "AutopilotFlightDirector", "updateFMSGuidance");

    const auto start_time = std::chrono::steady_clock::now();
    timingValidator.recordPhase("fms_update_start");

    std::shared_ptr<FMSAutopilotIntegration> fms_integration;
    uint64_t selection;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        fms_integration = fms_integration_;
        selection = mode_request_sequence_;
    }

    if (!fms_integration) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    const StatusCode update_result = fms_integration->updateGuidance(state, *this);
    timingValidator.recordPhase("fms_guidance_computed");

    const auto lateral_guidance = fms_integration->getCurrentLateralGuidance();
    const auto vertical_guidance = fms_integration->getCurrentVerticalGuidance();
    const auto nav_metrics = fms_integration->getNavigationPerformance();
    std::optional<AutopilotMode> reversion_mode;

    {
        std::unique_lock<std::mutex> lock(mutex_);
        // A change of mode or provider supersedes an outstanding calculation.
        if (selection != mode_request_sequence_ || fms_integration != fms_integration_) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        if (!AircraftStatePublisher::isFreshForControl(state)) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        fms_lateral_guidance_ = lateral_guidance;
        fms_vertical_guidance_ = vertical_guidance;

        fms_lateral_guidance_timestamp_ =
            lateral_guidance.has_value() && lateral_guidance->guidance_valid
                ? (lateral_guidance->external_source ? lateral_guidance->timestamp : state.timestamp)
                : TimePoint{};
        fms_vertical_guidance_timestamp_ =
            vertical_guidance.has_value() && vertical_guidance->guidance_valid
                ? (vertical_guidance->external_source ? vertical_guidance->timestamp : state.timestamp)
                : TimePoint{};

        const bool active_approach_mode = isApproachGuidanceMode(active_mode_);
        if (active_approach_mode) {
            refreshApproachCaptureUnlocked();
        }

        const bool lateral_available = hasCurrentFMSLateralGuidanceUnlocked();
        const bool vertical_available = hasCurrentFMSVerticalGuidanceUnlocked();
        const bool approach_lateral_command_lost =
            active_mode_ == AutopilotMode::APPROACH_LNAV && !lateral_available;
        const bool approach_vnav_command_lost =
            active_mode_ == AutopilotMode::APPROACH_VNAV &&
            (!lateral_available || !vertical_available);
        if (approach_lateral_command_lost || approach_vnav_command_lost) {
            // Missing guidance commands make the active approach unusable even
            // when the raw approach source still reports a capture.
            invalidateApproachCaptureUnlocked();
        }

        if (active_approach_mode && approach_capture_loss_pending_) {
            const auto failures = collectAutomaticReversionFailures(
                scheduler_aircraft_state_);
            const StatusCode reversion_status = checkModeReversionUnlocked(failures);
            if (reversion_status != StatusCode::OK) {
                return reversion_status;
            }
        }

        switch (active_mode_) {
            case AutopilotMode::NAVIGATION:
            case AutopilotMode::LNAV:
                if (!lateral_available) {
                    reversion_mode = AutopilotMode::HEADING_HOLD;
                }
                break;

            case AutopilotMode::VNAV:
                if (!vertical_available) {
                    reversion_mode = AutopilotMode::ALTITUDE_HOLD;
                }
                break;

            case AutopilotMode::LNAV_VNAV:
                if (lateral_available && vertical_available) {
                    break;
                }
                if (lateral_available) {
                    reversion_mode = AutopilotMode::LNAV;
                } else if (vertical_available) {
                    reversion_mode = AutopilotMode::VNAV;
                } else {
                    reversion_mode = AutopilotMode::ALTITUDE_HOLD;
                }
                break;

            default:
                break;
        }

        if (reversion_mode) {
            if (!beginModeSelectionUnlocked(*reversion_mode, lock) ||
                !scheduler_input_valid_ || validateScheduledStateUnlocked() != StatusCode::OK) {
                return StatusCode::ERROR_INVALID_STATE;
            }
            // Capture from the validated measurement, even when the incoming
            // navigation update contains unusable position or guidance data.
            if (*reversion_mode == AutopilotMode::HEADING_HOLD ||
                *reversion_mode == AutopilotMode::ALTITUDE_HOLD) {
                const double target = *reversion_mode == AutopilotMode::HEADING_HOLD
                    ? scheduler_aircraft_state_.heading : scheduler_aircraft_state_.altitude;
                const auto status = setModeTargetUnlocked(
                    *reversion_mode, target, ModeTargetSource::SYSTEM, TimePoint{});
                if (status != StatusCode::OK) {
                    return status;
                }
            }
            const auto status = engageModeUnlocked(
                *reversion_mode, EngagementSource::FMS_REVERSION);
            if (status != StatusCode::OK) {
                return status;
            }
        }

        if (update_result == StatusCode::OK) {
            switch (active_mode_) {
                case AutopilotMode::NAVIGATION:
                case AutopilotMode::LNAV: {
                    if (std::abs(nav_metrics.cross_track_error_nm) > 0.3) {
                        triggerCustomAutopilotAlert(
                            "LNAV cross track deviation",
                            AuralAlertPriority::CAUTION);
                    }

                    if (nav_metrics.distance_to_waypoint_nm < 2.0 &&
                        nav_metrics.distance_to_waypoint_nm > 0.0) {
                        triggerWaypointAlert("Approaching waypoint");
                    }
                    timingValidator.recordPhase("lnav_processing_complete");
                    break;
                }

                case AutopilotMode::VNAV: {
                    if (std::abs(nav_metrics.vertical_deviation_ft) > 100.0) {
                        triggerCustomAutopilotAlert(
                            "VNAV altitude deviation",
                            AuralAlertPriority::CAUTION);
                    }

                    const double target_altitude = fms_vertical_guidance_
                        ? fms_vertical_guidance_->target_altitude
                        : getModeTargetUnlocked(
                              AutopilotMode::VNAV,
                              std::numeric_limits<double>::quiet_NaN());
                    if (std::abs(state.altitude - target_altitude) < 1000.0) {
                        triggerAltitudeAlert(state.altitude, target_altitude, true);
                    }
                    timingValidator.recordPhase("vnav_processing_complete");
                    break;
                }

                case AutopilotMode::LNAV_VNAV: {
                    if (!nav_metrics.rnp_containment_assured) {
                        triggerCustomAutopilotAlert(
                            "RNP containment lost",
                            AuralAlertPriority::WARNING);
                    }
                    timingValidator.recordPhase("lnav_vnav_processing_complete");
                    break;
                }

                case AutopilotMode::APPROACH_LNAV:
                case AutopilotMode::APPROACH_VNAV: {
                    if (state.altitude < 500.0 &&
                        std::abs(nav_metrics.cross_track_error_nm) > 0.1) {
                        triggerCustomAutopilotAlert(
                            "Approach deviation",
                            AuralAlertPriority::CRITICAL);
                    }
                    timingValidator.recordPhase("approach_processing_complete");
                    break;
                }

                default:
                    break;
            }
        }
    }

    const auto update_time = std::chrono::steady_clock::now() - start_time;
    const double update_time_ms =
        std::chrono::duration<double, std::milli>(update_time).count();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        timing_metrics_["fms_update_time_ms"] = update_time_ms;
    }

    timingValidator.recordMetric("fms_update_time_ms", update_time_ms);
    timingValidator.recordPhase("fms_update_complete");

    const double MAX_FMS_UPDATE_TIME_MS = 50.0;
    if (update_time_ms > MAX_FMS_UPDATE_TIME_MS) {
        std::cerr << "WARNING: FMS update time violation: " << update_time_ms
                  << "ms exceeds " << MAX_FMS_UPDATE_TIME_MS << "ms limit" << std::endl;
    }

    return update_result;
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
    commands.valid = true;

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

    // No throttle change, use current thrust setting
    commands.throttle = state.thrust_setting_pct / 100.0;

    return commands;
}

ControlCommands ModeLogic::generateVNAVCommands(const AircraftState& state, double target_altitude) {
    ControlCommands commands;
    commands.valid = true;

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
        commands.elevator = elevatorFromPitchDemand(kp_vs * vs_error);
    } else {
        // Path mode - maintain optimal climb/descent rate
        double target_vs = (altitude_error > 0) ? 1500.0 : -1500.0; // fpm

        double vs_error = target_vs - state.vertical_speed;
        const double kp_vs = 0.003;
        commands.elevator = elevatorFromPitchDemand(kp_vs * vs_error);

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
    // Use a standard cruise altitude of 35000 feet as default
    ControlCommands vnav_commands = generateVNAVCommands(state, 35000.0);

    // Combine commands
    ControlCommands commands;
    commands.valid = true;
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
    commands.valid = true;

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
                      kd_aileron * state.roll_rate;

    // Maintain approach pitch attitude
    const double approach_pitch = 2.5; // Slight nose up
    commands.elevator = elevatorFromPitchDemand(
        0.3 * (approach_pitch - state.attitude.pitch));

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
    commands.valid = true;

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
        commands.elevator = elevatorFromPitchDemand(kp_vs * vs_error);
    } else {
        // Standard 3-degree glideslope
        // VS = Ground Speed * tan(3 degrees) * 101.3
        double ground_speed = state.airspeed; // Simplified
        double target_vs = -ground_speed * 0.0524 * 101.3; // 3-degree descent

        double vs_error = target_vs - state.vertical_speed;
        const double kp_vs = 0.005;
        commands.elevator = elevatorFromPitchDemand(kp_vs * vs_error);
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
