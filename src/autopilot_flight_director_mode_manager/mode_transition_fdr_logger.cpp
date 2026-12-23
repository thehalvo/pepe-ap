#include "mode_transition_fdr_logger.h"
#include "logger.h"
#include <sstream>
#include <iomanip>
#include <cmath>

namespace ap {

ModeTransitionFDRLogger::ModeTransitionFDRLogger(
    std::shared_ptr<FlightDataRecorderInterface> fdr_interface)
    : fdr_interface_(fdr_interface) {
}

StatusCode ModeTransitionFDRLogger::initialize(const ModeTransitionFDRLoggerConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        AP_LOG_WARNING(Subsystem::AUTOPILOT_DIRECTOR,
                      "Mode Transition FDR Logger already initialized");
        return StatusCode::ALREADY_INITIALIZED;
    }

    if (!fdr_interface_) {
        AP_LOG_ERROR(Subsystem::AUTOPILOT_DIRECTOR,
                    "Mode Transition FDR Logger requires valid FDR interface");
        return StatusCode::INVALID_PARAMETER;
    }

    config_ = config;
    initialization_time_ = std::chrono::steady_clock::now();

    // Register mode transition specific parameters with FDR
    StatusCode status = registerModeTransitionParameters();
    if (status != StatusCode::SUCCESS && status != StatusCode::ALREADY_EXISTS) {
        AP_LOG_ERROR(Subsystem::AUTOPILOT_DIRECTOR,
                    "Failed to register mode transition parameters with FDR");
        return status;
    }

    // Reset counters
    recorded_event_count_ = 0;
    recording_error_count_ = 0;
    transition_count_ = 0;
    successful_transitions_ = 0;
    failed_transitions_ = 0;
    aborted_transitions_ = 0;
    pilot_override_count_ = 0;
    mode_reversion_count_ = 0;
    conflict_count_ = 0;
    timing_violation_count_ = 0;
    handover_violation_count_ = 0;
    next_record_id_ = 1;
    last_event_times_.clear();

    initialized_ = true;
    healthy_ = true;

    AP_LOG_INFO(Subsystem::AUTOPILOT_DIRECTOR,
               "DR-AFDM-02: Mode Transition FDR Logger initialized for persistent transition logging");

    return StatusCode::OK;
}

StatusCode ModeTransitionFDRLogger::shutdown() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Record shutdown event with session summary
    if (fdr_interface_ && fdr_interface_->isHealthy()) {
        std::map<std::string, std::string> metadata;
        metadata["total_transitions"] = std::to_string(transition_count_.load());
        metadata["successful_transitions"] = std::to_string(successful_transitions_.load());
        metadata["failed_transitions"] = std::to_string(failed_transitions_.load());
        metadata["aborted_transitions"] = std::to_string(aborted_transitions_.load());
        metadata["pilot_overrides"] = std::to_string(pilot_override_count_.load());
        metadata["mode_reversions"] = std::to_string(mode_reversion_count_.load());
        metadata["conflicts_detected"] = std::to_string(conflict_count_.load());
        metadata["timing_violations"] = std::to_string(timing_violation_count_.load());
        metadata["handover_violations"] = std::to_string(handover_violation_count_.load());
        metadata["total_events_recorded"] = std::to_string(recorded_event_count_.load());
        metadata["recording_errors"] = std::to_string(recording_error_count_.load());

        fdr_interface_->recordEvent(
            "MODE_TRANSITION_LOGGER_SHUTDOWN",
            "Mode Transition FDR Logger shutting down with session summary",
            2,
            metadata);
    }

    initialized_ = false;
    healthy_ = false;

    AP_LOG_INFO(Subsystem::AUTOPILOT_DIRECTOR,
               "Mode Transition FDR Logger shutdown complete");

    return StatusCode::OK;
}

StatusCode ModeTransitionFDRLogger::registerModeTransitionParameters() {
    if (!fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    StatusCode registration_status = StatusCode::SUCCESS;
    const auto register_parameter = [this, &registration_status](
        const FDRParameter& parameter) {
        const StatusCode status = fdr_interface_->registerParameter(parameter);
        if (status != StatusCode::SUCCESS && status != StatusCode::ALREADY_EXISTS &&
            registration_status == StatusCode::SUCCESS) {
            registration_status = status;
        }
    };

    // Register mode transition event parameter
    FDRParameter transition_event = {
        ModeTransitionFDRParameters::MODE_TRANSITION_EVENT,
        "Mode Transition Event",
        "discrete",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 1.0f, 1.0f, 1, false,
        "DR-AFDM-02", "Event driven", true
    };
    register_parameter(transition_event);

    // Register from mode parameter
    FDRParameter from_mode = {
        ModeTransitionFDRParameters::FROM_MODE,
        "From Autopilot Mode",
        "enum",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 30.0f, 1.0f, 5, false,
        "DR-AFDM-02", "Event driven", true
    };
    register_parameter(from_mode);

    // Register to mode parameter
    FDRParameter to_mode = {
        ModeTransitionFDRParameters::TO_MODE,
        "To Autopilot Mode",
        "enum",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 30.0f, 1.0f, 5, false,
        "DR-AFDM-02", "Event driven", true
    };
    register_parameter(to_mode);

    // Register transition duration parameter
    FDRParameter duration = {
        ModeTransitionFDRParameters::TRANSITION_DURATION_MS,
        "Transition Duration",
        "ms",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 5000.0f, 1.0f, 14, false,
        "PR-AFDM-01", "Computed value", true
    };
    register_parameter(duration);

    // Register handover smoothness score
    FDRParameter smoothness = {
        ModeTransitionFDRParameters::HANDOVER_SMOOTHNESS_SCORE,
        "Handover Smoothness Score",
        "ratio",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 1.0f, 0.01f, 8, false,
        "PR-AFDM-02", "Computed value", true
    };
    register_parameter(smoothness);

    // Register pitch deviation parameter
    FDRParameter pitch_dev = {
        ModeTransitionFDRParameters::PITCH_DEVIATION_DEG,
        "Pitch Deviation During Handover",
        "degrees",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_16HZ,
        -10.0f, 10.0f, 0.1f, 12, true,
        "PR-AFDM-02", "Computed value", true
    };
    register_parameter(pitch_dev);

    // Register roll deviation parameter
    FDRParameter roll_dev = {
        ModeTransitionFDRParameters::ROLL_DEVIATION_DEG,
        "Roll Deviation During Handover",
        "degrees",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_16HZ,
        -10.0f, 10.0f, 0.1f, 12, true,
        "PR-AFDM-02", "Computed value", true
    };
    register_parameter(roll_dev);

    // Register yaw deviation parameter
    FDRParameter yaw_dev = {
        ModeTransitionFDRParameters::YAW_DEVIATION_DEG,
        "Yaw Deviation During Handover",
        "degrees",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_16HZ,
        -10.0f, 10.0f, 0.1f, 12, true,
        "PR-AFDM-02", "Computed value", true
    };
    register_parameter(yaw_dev);

    // Register transition success parameter
    FDRParameter success = {
        ModeTransitionFDRParameters::TRANSITION_SUCCESS,
        "Transition Success",
        "discrete",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_1HZ,
        0.0f, 1.0f, 1.0f, 1, false,
        "DR-AFDM-02", "Event driven", true
    };
    register_parameter(success);

    // Register timing compliant parameter
    FDRParameter timing = {
        ModeTransitionFDRParameters::TIMING_COMPLIANT,
        "Timing Compliance",
        "discrete",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_1HZ,
        0.0f, 1.0f, 1.0f, 1, false,
        "PR-AFDM-01", "Computed value", true
    };
    register_parameter(timing);

    // Register flight phase parameter
    FDRParameter phase = {
        ModeTransitionFDRParameters::FLIGHT_PHASE,
        "Flight Phase at Transition",
        "enum",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_1HZ,
        0.0f, 15.0f, 1.0f, 4, false,
        "DR-AFDM-02", "Event driven", true
    };
    register_parameter(phase);

    // Register pilot override parameter
    FDRParameter pilot_override = {
        ModeTransitionFDRParameters::PILOT_OVERRIDE_ACTIVE,
        "Pilot Override Active",
        "discrete",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 1.0f, 1.0f, 1, false,
        "PR-AFDM-05", "Event driven", true
    };
    register_parameter(pilot_override);

    // Register mode reversion event parameter
    FDRParameter reversion = {
        ModeTransitionFDRParameters::MODE_REVERSION_EVENT,
        "Mode Reversion Event",
        "discrete",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_1HZ,
        0.0f, 1.0f, 1.0f, 1, false,
        "FR-AFDM-08", "Event driven", true
    };
    register_parameter(reversion);

    // Register conflict detected parameter
    FDRParameter conflict = {
        ModeTransitionFDRParameters::CONFLICT_DETECTED,
        "Mode Conflict Detected",
        "discrete",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_1HZ,
        0.0f, 1.0f, 1.0f, 1, false,
        "SR-AFDM-03", "Event driven", true
    };
    register_parameter(conflict);

    // Register engagement time parameter
    FDRParameter engagement = {
        ModeTransitionFDRParameters::ENGAGEMENT_TIME_MS,
        "Mode Engagement Time",
        "ms",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 2000.0f, 1.0f, 12, false,
        "PR-AFDM-01", "Computed value", true
    };
    register_parameter(engagement);

    // Register annunciation time parameter
    FDRParameter annunciation = {
        ModeTransitionFDRParameters::ANNUNCIATION_TIME_MS,
        "Mode Annunciation Time",
        "ms",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 1000.0f, 1.0f, 10, false,
        "PR-AFDM-03", "Computed value", true
    };
    register_parameter(annunciation);

    AP_LOG_INFO(Subsystem::AUTOPILOT_DIRECTOR,
               "Registered mode transition parameters with Flight Data Recorder");

    return registration_status;
}

StatusCode ModeTransitionFDRLogger::recordTransitionStart(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    FlightPhase flight_phase,
    const AircraftState& aircraft_state,
    const TimePoint& transition_timestamp,
    uint64_t transition_sequence,
    const std::string& transition_reason) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_transition_logging) {
        return StatusCode::OK;
    }

    std::string event_key = std::string(ModeTransitionEventTypes::MODE_TRANSITION_STARTED) +
                           "_" + autopilotModeToString(to_mode);

    if (!shouldLogEvent(event_key)) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // Build event description
    std::ostringstream description;
    description << "Mode transition started: " << autopilotModeToString(from_mode)
                << " -> " << autopilotModeToString(to_mode)
                << " (phase: " << flightPhaseToString(flight_phase) << ")";
    if (!transition_reason.empty()) {
        description << " (reason: " << transition_reason << ")";
    }

    // Build metadata
    std::map<std::string, std::string> metadata = buildTransitionMetadata(from_mode, to_mode, flight_phase);
    auto state_metadata = buildAircraftStateMetadata(aircraft_state);
    metadata.insert(state_metadata.begin(), state_metadata.end());
    metadata["record_id"] = std::to_string(generateRecordId());
    const TimePoint recorded_at = transition_timestamp == TimePoint{}
        ? std::chrono::steady_clock::now() : transition_timestamp;
    metadata["transition_status"] = transition_sequence != 0U ? "committed" : "started";
    metadata["timestamp_us"] = std::to_string(
        std::chrono::duration_cast<std::chrono::microseconds>(
            recorded_at.time_since_epoch()).count());
    if (transition_sequence != 0U) {
        metadata["transition_sequence"] = std::to_string(transition_sequence);
    }
    if (!transition_reason.empty()) {
        metadata["transition_reason"] = transition_reason;
    }

    // Record event to FDR
    StatusCode status = fdr_interface_->recordEvent(
        ModeTransitionEventTypes::MODE_TRANSITION_STARTED,
        description.str(),
        config_.transition_start_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        transition_count_++;
        last_event_times_[event_key] = std::chrono::steady_clock::now();

        AP_LOG_INFO(Subsystem::AUTOPILOT_DIRECTOR,
                   std::string("DR-AFDM-02: Recorded mode transition start to FDR: ") + description.str());

        // Record discrete parameters
        if (config_.enable_timing_logging) {
            fdr_interface_->recordParameter(ModeTransitionFDRParameters::MODE_TRANSITION_EVENT, 1.0);
            fdr_interface_->recordParameter(
                ModeTransitionFDRParameters::FROM_MODE,
                static_cast<double>(from_mode));
            fdr_interface_->recordParameter(
                ModeTransitionFDRParameters::TO_MODE,
                static_cast<double>(to_mode));
            fdr_interface_->recordParameter(
                ModeTransitionFDRParameters::FLIGHT_PHASE,
                static_cast<double>(flight_phase));
        }

        // Record aircraft state if enabled
        if (config_.enable_aircraft_state_logging) {
            recordAircraftStateParameters(aircraft_state);
        }
    } else {
        recording_error_count_++;
        healthy_ = false;
        AP_LOG_ERROR(Subsystem::AUTOPILOT_DIRECTOR,
                    std::string("Failed to record mode transition start to FDR, status code: ") + std::to_string(static_cast<int>(status)));
    }

    return status;
}

StatusCode ModeTransitionFDRLogger::recordTransitionComplete(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    double engagement_time_ms,
    double transition_duration_ms,
    const TransitionValidationResult& handover_metrics,
    const AircraftState& aircraft_state) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_transition_logging) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    bool timing_compliant = (engagement_time_ms <= 1000.0);
    bool handover_compliant = handover_metrics.valid;

    // Build event description
    std::ostringstream description;
    description << "Mode transition completed: " << autopilotModeToString(from_mode)
                << " -> " << autopilotModeToString(to_mode)
                << " in " << std::fixed << std::setprecision(1) << engagement_time_ms << "ms"
                << " (timing: " << (timing_compliant ? "COMPLIANT" : "VIOLATION")
                << ", handover: " << (handover_compliant ? "SMOOTH" : "EXCEEDED") << ")";

    // Build metadata
    std::map<std::string, std::string> metadata = buildAircraftStateMetadata(aircraft_state);
    metadata["from_mode"] = autopilotModeToString(from_mode);
    metadata["to_mode"] = autopilotModeToString(to_mode);
    metadata["engagement_time_ms"] = std::to_string(engagement_time_ms);
    metadata["transition_duration_ms"] = std::to_string(transition_duration_ms);
    metadata["timing_compliant"] = timing_compliant ? "true" : "false";
    metadata["handover_compliant"] = handover_compliant ? "true" : "false";
    metadata["pitch_deviation_deg"] = std::to_string(handover_metrics.pitch_deviation);
    metadata["roll_deviation_deg"] = std::to_string(handover_metrics.bank_deviation);
    metadata["smoothness_score"] = std::to_string(handover_metrics.smoothness_score);
    metadata["meets_1s_requirement"] = (engagement_time_ms <= 1000.0) ? "true" : "false";
    metadata["meets_5deg_pitch_limit"] = handover_metrics.pitch_limit_ok ? "true" : "false";
    metadata["meets_5deg_bank_limit"] = handover_metrics.bank_limit_ok ? "true" : "false";

    StatusCode status = fdr_interface_->recordEvent(
        ModeTransitionEventTypes::MODE_TRANSITION_COMPLETED,
        description.str(),
        config_.transition_complete_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        successful_transitions_++;

        // Record parameters
        if (config_.enable_timing_logging) {
            fdr_interface_->recordParameter(
                ModeTransitionFDRParameters::TRANSITION_DURATION_MS, transition_duration_ms);
            fdr_interface_->recordParameter(
                ModeTransitionFDRParameters::ENGAGEMENT_TIME_MS, engagement_time_ms);
            fdr_interface_->recordParameter(
                ModeTransitionFDRParameters::TIMING_COMPLIANT, timing_compliant ? 1.0 : 0.0);
            fdr_interface_->recordParameter(
                ModeTransitionFDRParameters::TRANSITION_SUCCESS, 1.0);
        }

        if (config_.enable_handover_logging) {
            fdr_interface_->recordParameter(
                ModeTransitionFDRParameters::HANDOVER_SMOOTHNESS_SCORE, handover_metrics.smoothness_score);
            fdr_interface_->recordParameter(
                ModeTransitionFDRParameters::PITCH_DEVIATION_DEG, handover_metrics.pitch_deviation);
            fdr_interface_->recordParameter(
                ModeTransitionFDRParameters::ROLL_DEVIATION_DEG, handover_metrics.bank_deviation);
        }

        if (!timing_compliant) {
            timing_violation_count_++;
        }
        if (!handover_compliant) {
            handover_violation_count_++;
        }

        AP_LOG_INFO(Subsystem::AUTOPILOT_DIRECTOR,
                   "DR-AFDM-02: Recorded mode transition complete to FDR");
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode ModeTransitionFDRLogger::recordTransitionFailure(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const std::string& failure_reason,
    const AircraftState& aircraft_state) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_transition_logging) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream description;
    description << "Mode transition FAILED: " << autopilotModeToString(from_mode)
                << " -> " << autopilotModeToString(to_mode)
                << " reason: " << failure_reason;

    std::map<std::string, std::string> metadata = buildAircraftStateMetadata(aircraft_state);
    metadata["from_mode"] = autopilotModeToString(from_mode);
    metadata["to_mode"] = autopilotModeToString(to_mode);
    metadata["failure_reason"] = failure_reason;

    StatusCode status = fdr_interface_->recordEvent(
        ModeTransitionEventTypes::MODE_TRANSITION_FAILED,
        description.str(),
        config_.transition_failure_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        failed_transitions_++;

        fdr_interface_->recordParameter(ModeTransitionFDRParameters::TRANSITION_SUCCESS, 0.0);

        AP_LOG_WARNING(Subsystem::AUTOPILOT_DIRECTOR,
                      std::string("DR-AFDM-02: Recorded mode transition failure to FDR: ") + failure_reason);
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode ModeTransitionFDRLogger::recordTransitionAbort(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const std::string& abort_reason,
    double partial_progress,
    const AircraftState& aircraft_state) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_transition_logging) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream description;
    description << "Mode transition ABORTED: " << autopilotModeToString(from_mode)
                << " -> " << autopilotModeToString(to_mode)
                << " at " << std::fixed << std::setprecision(1) << (partial_progress * 100.0) << "%"
                << " reason: " << abort_reason;

    std::map<std::string, std::string> metadata = buildAircraftStateMetadata(aircraft_state);
    metadata["from_mode"] = autopilotModeToString(from_mode);
    metadata["to_mode"] = autopilotModeToString(to_mode);
    metadata["abort_reason"] = abort_reason;
    metadata["partial_progress"] = std::to_string(partial_progress);

    StatusCode status = fdr_interface_->recordEvent(
        ModeTransitionEventTypes::MODE_TRANSITION_ABORTED,
        description.str(),
        config_.transition_failure_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        aborted_transitions_++;

        AP_LOG_WARNING(Subsystem::AUTOPILOT_DIRECTOR,
                      std::string("DR-AFDM-02: Recorded mode transition abort to FDR: ") + abort_reason);
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode ModeTransitionFDRLogger::recordPilotOverride(
    AutopilotMode active_mode,
    double override_detection_time_ms,
    const AircraftState& aircraft_state) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_transition_logging) {
        return StatusCode::OK;
    }

    if (!shouldLogEvent(ModeTransitionEventTypes::PILOT_OVERRIDE_DETECTED)) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    bool timing_compliant = (override_detection_time_ms <= 100.0);

    std::ostringstream description;
    description << "Pilot override detected during " << autopilotModeToString(active_mode)
                << " mode, detection time: " << std::fixed << std::setprecision(1)
                << override_detection_time_ms << "ms"
                << " (" << (timing_compliant ? "COMPLIANT" : "VIOLATION") << ")";

    std::map<std::string, std::string> metadata = buildAircraftStateMetadata(aircraft_state);
    metadata["active_mode"] = autopilotModeToString(active_mode);
    metadata["detection_time_ms"] = std::to_string(override_detection_time_ms);
    metadata["meets_100ms_requirement"] = timing_compliant ? "true" : "false";

    StatusCode status = fdr_interface_->recordEvent(
        ModeTransitionEventTypes::PILOT_OVERRIDE_DETECTED,
        description.str(),
        timing_compliant ? config_.transition_start_severity : config_.timing_violation_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        pilot_override_count_++;
        last_event_times_[ModeTransitionEventTypes::PILOT_OVERRIDE_DETECTED] = std::chrono::steady_clock::now();

        fdr_interface_->recordParameter(ModeTransitionFDRParameters::PILOT_OVERRIDE_ACTIVE, 1.0);

        if (!timing_compliant) {
            timing_violation_count_++;
        }

        AP_LOG_INFO(Subsystem::AUTOPILOT_DIRECTOR,
                   "DR-AFDM-02: Recorded pilot override to FDR");
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode ModeTransitionFDRLogger::recordModeReversion(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const std::string& reversion_reason,
    const AircraftState& aircraft_state) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_transition_logging) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream description;
    description << "Mode reversion: " << autopilotModeToString(from_mode)
                << " -> " << autopilotModeToString(to_mode)
                << " reason: " << reversion_reason;

    std::map<std::string, std::string> metadata = buildAircraftStateMetadata(aircraft_state);
    metadata["from_mode"] = autopilotModeToString(from_mode);
    metadata["to_mode"] = autopilotModeToString(to_mode);
    metadata["reversion_reason"] = reversion_reason;

    StatusCode status = fdr_interface_->recordEvent(
        ModeTransitionEventTypes::MODE_REVERSION,
        description.str(),
        config_.transition_failure_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        mode_reversion_count_++;

        fdr_interface_->recordParameter(ModeTransitionFDRParameters::MODE_REVERSION_EVENT, 1.0);

        AP_LOG_WARNING(Subsystem::AUTOPILOT_DIRECTOR,
                      std::string("DR-AFDM-02: Recorded mode reversion to FDR: ") + reversion_reason);
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode ModeTransitionFDRLogger::recordModeConflict(
    AutopilotMode requested_mode,
    AutopilotMode conflicting_mode,
    const std::string& conflict_description) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_transition_logging) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream description;
    description << "Mode conflict detected: " << autopilotModeToString(requested_mode)
                << " conflicts with " << autopilotModeToString(conflicting_mode)
                << " (" << conflict_description << ")";

    std::map<std::string, std::string> metadata;
    metadata["requested_mode"] = autopilotModeToString(requested_mode);
    metadata["conflicting_mode"] = autopilotModeToString(conflicting_mode);
    metadata["conflict_description"] = conflict_description;

    StatusCode status = fdr_interface_->recordEvent(
        ModeTransitionEventTypes::MODE_CONFLICT_DETECTED,
        description.str(),
        config_.transition_failure_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        conflict_count_++;

        fdr_interface_->recordParameter(ModeTransitionFDRParameters::CONFLICT_DETECTED, 1.0);

        AP_LOG_WARNING(Subsystem::AUTOPILOT_DIRECTOR,
                      std::string("SR-AFDM-03: Recorded mode conflict to FDR: ") + conflict_description);
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode ModeTransitionFDRLogger::recordTimingCompliance(
    double engagement_time_ms,
    double annunciation_time_ms,
    bool meets_1s_engagement,
    bool meets_500ms_annunciation) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_timing_logging) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    bool fully_compliant = meets_1s_engagement && meets_500ms_annunciation;

    std::map<std::string, std::string> metadata;
    metadata["engagement_time_ms"] = std::to_string(engagement_time_ms);
    metadata["annunciation_time_ms"] = std::to_string(annunciation_time_ms);
    metadata["meets_1s_engagement"] = meets_1s_engagement ? "true" : "false";
    metadata["meets_500ms_annunciation"] = meets_500ms_annunciation ? "true" : "false";

    std::ostringstream description;
    description << "Mode timing: engagement=" << std::fixed << std::setprecision(1)
                << engagement_time_ms << "ms, annunciation=" << annunciation_time_ms << "ms "
                << (fully_compliant ? "[COMPLIANT]" : "[VIOLATION]");

    uint8_t severity = fully_compliant ? 2 : config_.timing_violation_severity;

    if (!fully_compliant) {
        timing_violation_count_++;
    }

    StatusCode status = fdr_interface_->recordEvent(
        fully_compliant ? "MODE_TIMING_COMPLIANT" : ModeTransitionEventTypes::TIMING_VIOLATION,
        description.str(),
        severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;

        fdr_interface_->recordParameter(
            ModeTransitionFDRParameters::ENGAGEMENT_TIME_MS, engagement_time_ms);
        fdr_interface_->recordParameter(
            ModeTransitionFDRParameters::ANNUNCIATION_TIME_MS, annunciation_time_ms);
        fdr_interface_->recordParameter(
            ModeTransitionFDRParameters::TIMING_COMPLIANT, fully_compliant ? 1.0 : 0.0);

        if (!fully_compliant) {
            AP_LOG_ERROR(Subsystem::AUTOPILOT_DIRECTOR,
                        "PR-AFDM-01/03: Timing violation recorded to FDR");
        }
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode ModeTransitionFDRLogger::recordHandoverLimitExceedance(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    double pitch_deviation,
    double roll_deviation,
    const AircraftState& aircraft_state) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_handover_logging) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream description;
    description << "Handover limit exceeded during " << autopilotModeToString(from_mode)
                << " -> " << autopilotModeToString(to_mode)
                << ": pitch_dev=" << std::fixed << std::setprecision(2) << pitch_deviation
                << " deg, roll_dev=" << roll_deviation << " deg (limit: +/- 5 deg)";

    std::map<std::string, std::string> metadata = buildAircraftStateMetadata(aircraft_state);
    metadata["from_mode"] = autopilotModeToString(from_mode);
    metadata["to_mode"] = autopilotModeToString(to_mode);
    metadata["pitch_deviation_deg"] = std::to_string(pitch_deviation);
    metadata["roll_deviation_deg"] = std::to_string(roll_deviation);
    metadata["limit_deg"] = "5.0";
    metadata["pitch_exceeded"] = (std::abs(pitch_deviation) > 5.0) ? "true" : "false";
    metadata["roll_exceeded"] = (std::abs(roll_deviation) > 5.0) ? "true" : "false";

    StatusCode status = fdr_interface_->recordEvent(
        ModeTransitionEventTypes::HANDOVER_LIMIT_EXCEEDED,
        description.str(),
        config_.timing_violation_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        handover_violation_count_++;

        fdr_interface_->recordParameter(
            ModeTransitionFDRParameters::PITCH_DEVIATION_DEG, pitch_deviation);
        fdr_interface_->recordParameter(
            ModeTransitionFDRParameters::ROLL_DEVIATION_DEG, roll_deviation);

        AP_LOG_ERROR(Subsystem::AUTOPILOT_DIRECTOR,
                    "PR-AFDM-02: Handover limit exceedance recorded to FDR");
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode ModeTransitionFDRLogger::recordTransitionRecord(const ModeTransitionRecord& record) {
    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream description;
    description << "Mode transition record: " << autopilotModeToString(record.from_mode)
                << " -> " << autopilotModeToString(record.to_mode)
                << " [" << (record.transition_successful ? "SUCCESS" : "FAILED") << "]"
                << " duration=" << std::fixed << std::setprecision(1) << record.transition_duration_ms << "ms";

    std::map<std::string, std::string> metadata;
    metadata["record_id"] = std::to_string(record.record_id);
    metadata["from_mode"] = autopilotModeToString(record.from_mode);
    metadata["to_mode"] = autopilotModeToString(record.to_mode);
    metadata["flight_phase"] = flightPhaseToString(record.flight_phase);
    metadata["transition_successful"] = record.transition_successful ? "true" : "false";
    metadata["timing_compliant"] = record.timing_compliant ? "true" : "false";
    metadata["engagement_time_ms"] = std::to_string(record.engagement_time_ms);
    metadata["transition_duration_ms"] = std::to_string(record.transition_duration_ms);
    metadata["annunciation_time_ms"] = std::to_string(record.annunciation_time_ms);
    metadata["pitch_deviation_deg"] = std::to_string(record.pitch_deviation_deg);
    metadata["roll_deviation_deg"] = std::to_string(record.roll_deviation_deg);
    metadata["yaw_deviation_deg"] = std::to_string(record.yaw_deviation_deg);
    metadata["handover_smoothness_score"] = std::to_string(record.handover_smoothness_score);
    metadata["pilot_override_active"] = record.pilot_override_active ? "true" : "false";
    metadata["conflict_detected"] = record.conflict_detected ? "true" : "false";

    if (!record.abort_reason.empty()) {
        metadata["abort_reason"] = record.abort_reason;
    }
    if (!record.additional_info.empty()) {
        metadata["additional_info"] = record.additional_info;
    }

    uint8_t severity = record.transition_successful ?
        config_.transition_complete_severity : config_.transition_failure_severity;

    StatusCode status = fdr_interface_->recordEvent(
        record.transition_successful ?
            ModeTransitionEventTypes::MODE_TRANSITION_COMPLETED :
            ModeTransitionEventTypes::MODE_TRANSITION_FAILED,
        description.str(),
        severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;

        // Record all parameters
        std::map<uint16_t, double> parameters;
        parameters[ModeTransitionFDRParameters::FROM_MODE] = static_cast<double>(record.from_mode);
        parameters[ModeTransitionFDRParameters::TO_MODE] = static_cast<double>(record.to_mode);
        parameters[ModeTransitionFDRParameters::FLIGHT_PHASE] = static_cast<double>(record.flight_phase);
        parameters[ModeTransitionFDRParameters::TRANSITION_SUCCESS] = record.transition_successful ? 1.0 : 0.0;
        parameters[ModeTransitionFDRParameters::TIMING_COMPLIANT] = record.timing_compliant ? 1.0 : 0.0;
        parameters[ModeTransitionFDRParameters::ENGAGEMENT_TIME_MS] = record.engagement_time_ms;
        parameters[ModeTransitionFDRParameters::TRANSITION_DURATION_MS] = record.transition_duration_ms;
        parameters[ModeTransitionFDRParameters::ANNUNCIATION_TIME_MS] = record.annunciation_time_ms;
        parameters[ModeTransitionFDRParameters::PITCH_DEVIATION_DEG] = record.pitch_deviation_deg;
        parameters[ModeTransitionFDRParameters::ROLL_DEVIATION_DEG] = record.roll_deviation_deg;
        parameters[ModeTransitionFDRParameters::YAW_DEVIATION_DEG] = record.yaw_deviation_deg;
        parameters[ModeTransitionFDRParameters::HANDOVER_SMOOTHNESS_SCORE] = record.handover_smoothness_score;
        parameters[ModeTransitionFDRParameters::PILOT_OVERRIDE_ACTIVE] = record.pilot_override_active ? 1.0 : 0.0;
        parameters[ModeTransitionFDRParameters::CONFLICT_DETECTED] = record.conflict_detected ? 1.0 : 0.0;

        fdr_interface_->recordParameters(parameters);

        AP_LOG_INFO(Subsystem::AUTOPILOT_DIRECTOR,
                   std::string("DR-AFDM-02: Recorded complete transition record to FDR: id=") + std::to_string(record.record_id));
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode ModeTransitionFDRLogger::recordCertificationTest(
    const std::string& test_id,
    const std::string& test_phase,
    bool test_passed,
    const std::map<std::string, double>& test_results) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_certification_logging) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    FDRCertificationData cert_data;
    cert_data.test_id = test_id;
    cert_data.test_phase = test_phase;
    cert_data.start_time = std::chrono::steady_clock::now();
    cert_data.end_time = cert_data.start_time;
    cert_data.test_passed = test_passed;
    cert_data.certification_level = "DAL_B";
    cert_data.approver = "MODE_TRANSITION_TEST_FRAMEWORK";
    cert_data.results = test_results;

    // Add standard pass criteria
    cert_data.pass_criteria.push_back("Mode engagement within 1 second");
    cert_data.pass_criteria.push_back("No attitude deviation exceeding 5 degrees");
    cert_data.pass_criteria.push_back("Annunciation update within 0.5 seconds");
    cert_data.pass_criteria.push_back("Pilot override detection within 100ms");

    StatusCode status = fdr_interface_->recordCertificationData(cert_data);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        AP_LOG_INFO(Subsystem::AUTOPILOT_DIRECTOR,
                   std::string("Recorded mode transition certification test to FDR: ") + test_id
                   + " result=" + (test_passed ? "PASS" : "FAIL"));
    } else {
        recording_error_count_++;
    }

    return status;
}

bool ModeTransitionFDRLogger::isHealthy() const {
    return initialized_ && healthy_ && fdr_interface_ && fdr_interface_->isHealthy();
}

uint64_t ModeTransitionFDRLogger::getRecordedEventCount() const {
    return recorded_event_count_;
}

uint64_t ModeTransitionFDRLogger::getRecordingErrorCount() const {
    return recording_error_count_;
}

uint64_t ModeTransitionFDRLogger::getTransitionCount() const {
    return transition_count_;
}

std::string ModeTransitionFDRLogger::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "\n========== DR-AFDM-02 COMPLIANCE REPORT ==========\n";
    report << "Mode Transition Persistent Logging Status\n\n";

    auto now = std::chrono::steady_clock::now();
    auto runtime = std::chrono::duration_cast<std::chrono::seconds>(
        now - initialization_time_).count();

    report << "RUNTIME STATISTICS:\n";
    report << "  Logger Initialized: " << (initialized_ ? "YES" : "NO") << "\n";
    report << "  Logger Healthy: " << (healthy_ ? "YES" : "NO") << "\n";
    report << "  Runtime: " << runtime << " seconds\n\n";

    report << "TRANSITION RECORDING STATISTICS:\n";
    report << "  Total Events Recorded: " << recorded_event_count_.load() << "\n";
    report << "  Recording Errors: " << recording_error_count_.load() << "\n";
    report << "  Total Transitions: " << transition_count_.load() << "\n";
    report << "  Successful Transitions: " << successful_transitions_.load() << "\n";
    report << "  Failed Transitions: " << failed_transitions_.load() << "\n";
    report << "  Aborted Transitions: " << aborted_transitions_.load() << "\n";
    report << "  Pilot Overrides: " << pilot_override_count_.load() << "\n";
    report << "  Mode Reversions: " << mode_reversion_count_.load() << "\n";
    report << "  Conflicts Detected: " << conflict_count_.load() << "\n";
    report << "  Timing Violations: " << timing_violation_count_.load() << "\n";
    report << "  Handover Violations: " << handover_violation_count_.load() << "\n\n";

    double error_rate = (recorded_event_count_ > 0) ?
        (static_cast<double>(recording_error_count_) / recorded_event_count_ * 100.0) : 0.0;

    double success_rate = (transition_count_ > 0) ?
        (static_cast<double>(successful_transitions_) / transition_count_ * 100.0) : 0.0;

    report << "DR-AFDM-02 COMPLIANCE STATUS:\n";
    report << "  Transition Logging: " << (transition_count_ > 0 ? "ACTIVE" : "PENDING") << "\n";
    report << "  Timestamp Recording: ENABLED\n";
    report << "  Post Flight Analysis Ready: YES\n";
    report << "  Recording Error Rate: " << std::fixed << std::setprecision(2)
           << error_rate << "%\n";
    report << "  Transition Success Rate: " << success_rate << "%\n";
    report << "  Overall Compliance: " << (error_rate < 1.0 ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

    report << "\nPR-AFDM TIMING COMPLIANCE:\n";
    report << "  PR-AFDM-01 (1s engagement): "
           << (timing_violation_count_ == 0 ? "COMPLIANT" : "VIOLATIONS DETECTED") << "\n";
    report << "  PR-AFDM-02 (5 deg limit): "
           << (handover_violation_count_ == 0 ? "COMPLIANT" : "VIOLATIONS DETECTED") << "\n";

    report << "\n========== END REPORT ==========\n";

    return report.str();
}

std::string ModeTransitionFDRLogger::autopilotModeToString(AutopilotMode mode) const {
    switch (mode) {
        case AutopilotMode::NONE: return "NONE";
        case AutopilotMode::ALTITUDE_HOLD: return "ALTITUDE_HOLD";
        case AutopilotMode::HEADING_HOLD: return "HEADING_HOLD";
        case AutopilotMode::APPROACH: return "APPROACH";
        case AutopilotMode::GO_AROUND: return "GO_AROUND";
        case AutopilotMode::CLIMB: return "CLIMB";
        case AutopilotMode::DESCENT: return "DESCENT";
        case AutopilotMode::LNAV: return "LNAV";
        case AutopilotMode::VNAV: return "VNAV";
        case AutopilotMode::LNAV_VNAV: return "LNAV_VNAV";
        case AutopilotMode::APPROACH_LNAV: return "APPROACH_LNAV";
        case AutopilotMode::APPROACH_VNAV: return "APPROACH_VNAV";
        case AutopilotMode::AUTOLAND: return "AUTOLAND";
        case AutopilotMode::LANDING: return "LANDING";
        case AutopilotMode::ROLLOUT: return "ROLLOUT";
        case AutopilotMode::EMERGENCY_DESCENT: return "EMERGENCY_DESCENT";
        case AutopilotMode::WINDSHEAR_ESCAPE: return "WINDSHEAR_ESCAPE";
        case AutopilotMode::VERTICAL_SPEED: return "VERTICAL_SPEED";
        case AutopilotMode::FLIGHT_LEVEL_CHANGE: return "FLIGHT_LEVEL_CHANGE";
        case AutopilotMode::NAVIGATION: return "NAVIGATION";
        case AutopilotMode::FPA: return "FPA";
        case AutopilotMode::IAS_MACH_HOLD: return "IAS_MACH_HOLD";
        case AutopilotMode::SPEED: return "SPEED";
        default: return "UNKNOWN";
    }
}

std::string ModeTransitionFDRLogger::flightPhaseToString(FlightPhase phase) const {
    switch (phase) {
        case FlightPhase::TAXI: return "TAXI";
        case FlightPhase::TAKEOFF_ROLL: return "TAKEOFF_ROLL";
        case FlightPhase::INITIAL_CLIMB: return "INITIAL_CLIMB";
        case FlightPhase::CLIMB: return "CLIMB";
        case FlightPhase::CRUISE: return "CRUISE";
        case FlightPhase::DESCENT: return "DESCENT";
        case FlightPhase::APPROACH: return "APPROACH";
        case FlightPhase::LANDING: return "LANDING";
        case FlightPhase::ROLLOUT: return "ROLLOUT";
        case FlightPhase::EMERGENCY: return "EMERGENCY";
        default: return "UNKNOWN";
    }
}

std::map<std::string, std::string> ModeTransitionFDRLogger::buildAircraftStateMetadata(
    const AircraftState& state) const {

    std::map<std::string, std::string> metadata;

    metadata["airspeed_kts"] = std::to_string(state.airspeed);
    metadata["altitude_ft"] = std::to_string(state.altitude);
    metadata["pitch_deg"] = std::to_string(state.attitude.pitch);
    metadata["roll_deg"] = std::to_string(state.attitude.roll);
    metadata["heading_deg"] = std::to_string(state.attitude.yaw);
    metadata["vertical_speed_fpm"] = std::to_string(state.vertical_speed);

    return metadata;
}

std::map<std::string, std::string> ModeTransitionFDRLogger::buildTransitionMetadata(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    FlightPhase flight_phase) const {

    std::map<std::string, std::string> metadata;

    metadata["from_mode"] = autopilotModeToString(from_mode);
    metadata["to_mode"] = autopilotModeToString(to_mode);
    metadata["flight_phase"] = flightPhaseToString(flight_phase);

    return metadata;
}

bool ModeTransitionFDRLogger::shouldLogEvent(const std::string& event_type) const {
    auto now = std::chrono::steady_clock::now();

    auto it = last_event_times_.find(event_type);
    if (it == last_event_times_.end()) {
        return true;
    }

    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - it->second).count();

    return elapsed >= static_cast<int64_t>(config_.min_event_interval_ms);
}

StatusCode ModeTransitionFDRLogger::recordAircraftStateParameters(const AircraftState& state) {
    if (!fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Use standard FDR parameters for aircraft state
    std::map<uint16_t, double> parameters;
    parameters[static_cast<uint16_t>(FDRStandardParameters::AIRSPEED.parameter_id)] = state.airspeed;
    parameters[static_cast<uint16_t>(FDRStandardParameters::ALTITUDE.parameter_id)] = state.altitude;
    parameters[static_cast<uint16_t>(FDRStandardParameters::PITCH_ATTITUDE.parameter_id)] = state.attitude.pitch;
    parameters[static_cast<uint16_t>(FDRStandardParameters::ROLL_ATTITUDE.parameter_id)] = state.attitude.roll;
    parameters[static_cast<uint16_t>(FDRStandardParameters::HEADING.parameter_id)] = state.attitude.yaw;

    return fdr_interface_->recordParameters(parameters);
}

uint64_t ModeTransitionFDRLogger::generateRecordId() {
    return next_record_id_++;
}

std::unique_ptr<ModeTransitionFDRLogger> createModeTransitionFDRLogger(
    std::shared_ptr<FlightDataRecorderInterface> fdr_interface) {

    auto logger = std::make_unique<ModeTransitionFDRLogger>(fdr_interface);
    return logger;
}

} // namespace ap
