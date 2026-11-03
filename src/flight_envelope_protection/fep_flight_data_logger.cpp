#include "fep_flight_data_logger.h"
#include "logger.h"
#include <sstream>
#include <iomanip>
#include <cmath>

namespace ap {

FEPFlightDataLogger::FEPFlightDataLogger(
    std::shared_ptr<FlightDataRecorderInterface> fdr_interface)
    : fdr_interface_(fdr_interface) {
}

StatusCode FEPFlightDataLogger::initialize(const FEPFlightDataLoggerConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "FEP Flight Data Logger already initialized");
        return StatusCode::ALREADY_INITIALIZED;
    }

    if (!fdr_interface_) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "FEP Flight Data Logger requires valid FDR interface");
        return StatusCode::INVALID_PARAMETER;
    }
    if (!fdr_interface_->isHealthy()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "FEP Flight Data Logger requires a healthy FDR interface");
        return StatusCode::NOT_INITIALIZED;
    }

    config_ = config;
    initialization_time_ = std::chrono::steady_clock::now();

    // Register FEP specific parameters with FDR
    StatusCode status = registerFEPParameters();
    if (status != StatusCode::SUCCESS && status != StatusCode::ALREADY_EXISTS) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Failed to register FEP parameters with FDR");
        return status;
    }

    // Reset counters
    recorded_event_count_ = 0;
    recording_error_count_ = 0;
    activation_count_ = 0;
    violation_count_ = 0;
    override_count_ = 0;
    recovery_count_ = 0;
    timing_violation_count_ = 0;
    last_event_times_.clear();

    initialized_ = true;
    healthy_ = true;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "DR-FEP-03: FEP Flight Data Logger initialized for persistent activation logging");

    return StatusCode::OK;
}

StatusCode FEPFlightDataLogger::shutdown() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Record shutdown event
    if (fdr_interface_ && fdr_interface_->isHealthy()) {
        std::map<std::string, std::string> metadata;
        metadata["total_activations"] = std::to_string(activation_count_.load());
        metadata["total_violations"] = std::to_string(violation_count_.load());
        metadata["total_overrides"] = std::to_string(override_count_.load());
        metadata["total_recoveries"] = std::to_string(recovery_count_.load());
        metadata["timing_violations"] = std::to_string(timing_violation_count_.load());
        metadata["total_events_recorded"] = std::to_string(recorded_event_count_.load());
        metadata["recording_errors"] = std::to_string(recording_error_count_.load());

        fdr_interface_->recordEvent(
            "FEP_LOGGER_SHUTDOWN",
            "FEP Flight Data Logger shutting down with session summary",
            2,
            metadata);
    }

    initialized_ = false;
    healthy_ = false;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "FEP Flight Data Logger shutdown complete");

    return StatusCode::OK;
}

StatusCode FEPFlightDataLogger::registerFEPParameters() {
    if (!fdr_interface_ || !fdr_interface_->isHealthy()) {
        return StatusCode::NOT_INITIALIZED;
    }

    const auto require_registration = [this](const FDRParameter& parameter) {
        const StatusCode status = fdr_interface_->registerParameter(parameter);
        return status == StatusCode::SUCCESS || status == StatusCode::ALREADY_EXISTS
            ? StatusCode::SUCCESS
            : status;
    };

    // Register FEP activation event parameter
    FDRParameter fep_activation = {
        FEPFDRParameters::FEP_ACTIVATION_EVENT,
        "FEP Activation Event",
        "discrete",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 1.0f, 1.0f, 1, false,
        "DR-FEP-03", "Event driven", true
    };
    if (const auto status = require_registration(fep_activation);
        status != StatusCode::SUCCESS) return status;

    // Register protection type parameter
    FDRParameter fep_type = {
        FEPFDRParameters::FEP_PROTECTION_TYPE,
        "FEP Protection Type",
        "enum",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 10.0f, 1.0f, 4, false,
        "DR-FEP-03", "Event driven", true
    };
    if (const auto status = require_registration(fep_type);
        status != StatusCode::SUCCESS) return status;

    // Register violation magnitude parameter
    FDRParameter fep_violation = {
        FEPFDRParameters::FEP_VIOLATION_MAGNITUDE,
        "FEP Violation Magnitude",
        "percent",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 100.0f, 0.1f, 12, false,
        "DR-FEP-03", "Computed value", true
    };
    if (const auto status = require_registration(fep_violation);
        status != StatusCode::SUCCESS) return status;

    // Register limit value parameter
    FDRParameter fep_limit = {
        FEPFDRParameters::FEP_LIMIT_VALUE,
        "FEP Limit Value",
        "units",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        -1000.0f, 1000.0f, 0.01f, 16, true,
        "DR-FEP-03", "Computed value", true
    };
    if (const auto status = require_registration(fep_limit);
        status != StatusCode::SUCCESS) return status;

    // Register current value parameter
    FDRParameter fep_current = {
        FEPFDRParameters::FEP_CURRENT_VALUE,
        "FEP Current Value",
        "units",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        -1000.0f, 1000.0f, 0.01f, 16, true,
        "DR-FEP-03", "Direct measurement", true
    };
    if (const auto status = require_registration(fep_current);
        status != StatusCode::SUCCESS) return status;

    // Register recovery time parameter
    FDRParameter fep_recovery = {
        FEPFDRParameters::FEP_RECOVERY_TIME,
        "FEP Recovery Time",
        "ms",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_1HZ,
        0.0f, 10000.0f, 1.0f, 14, false,
        "PR-FEP-06", "Computed value", true
    };
    if (const auto status = require_registration(fep_recovery);
        status != StatusCode::SUCCESS) return status;

    // Register override command parameters
    FDRParameter fep_elev_override = {
        FEPFDRParameters::FEP_OVERRIDE_ELEVATOR,
        "FEP Elevator Override",
        "degrees",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_16HZ,
        -30.0f, 30.0f, 0.1f, 12, true,
        "DR-FEP-03", "Computed value", true
    };
    if (const auto status = require_registration(fep_elev_override);
        status != StatusCode::SUCCESS) return status;

    FDRParameter fep_ail_override = {
        FEPFDRParameters::FEP_OVERRIDE_AILERON,
        "FEP Aileron Override",
        "degrees",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_16HZ,
        -30.0f, 30.0f, 0.1f, 12, true,
        "DR-FEP-03", "Computed value", true
    };
    if (const auto status = require_registration(fep_ail_override);
        status != StatusCode::SUCCESS) return status;

    FDRParameter fep_rud_override = {
        FEPFDRParameters::FEP_OVERRIDE_RUDDER,
        "FEP Rudder Override",
        "degrees",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_16HZ,
        -30.0f, 30.0f, 0.1f, 12, true,
        "DR-FEP-03", "Computed value", true
    };
    if (const auto status = require_registration(fep_rud_override);
        status != StatusCode::SUCCESS) return status;

    // Register timing compliance parameter
    FDRParameter fep_timing = {
        FEPFDRParameters::FEP_TIMING_COMPLIANCE,
        "FEP Timing Compliance",
        "discrete",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 1.0f, 1.0f, 1, false,
        "PR-FEP-01", "Computed value", true
    };
    if (const auto status = require_registration(fep_timing);
        status != StatusCode::SUCCESS) return status;

    // Register aircraft state parameters for FEP context
    FDRParameter fep_airspeed = {
        FEPFDRParameters::FEP_AIRCRAFT_AIRSPEED,
        "FEP Aircraft Airspeed",
        "knots",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 600.0f, 0.5f, 12, false,
        "DR-FEP-03", "Direct measurement", true
    };
    if (const auto status = require_registration(fep_airspeed);
        status != StatusCode::SUCCESS) return status;

    FDRParameter fep_altitude = {
        FEPFDRParameters::FEP_AIRCRAFT_ALTITUDE,
        "FEP Aircraft Altitude",
        "feet",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        -2000.0f, 60000.0f, 1.0f, 18, true,
        "DR-FEP-03", "Direct measurement", true
    };
    if (const auto status = require_registration(fep_altitude);
        status != StatusCode::SUCCESS) return status;

    FDRParameter fep_aoa = {
        FEPFDRParameters::FEP_AIRCRAFT_AOA,
        "FEP Aircraft AoA",
        "degrees",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_16HZ,
        -20.0f, 40.0f, 0.1f, 12, true,
        "DR-FEP-03", "Direct measurement", true
    };
    if (const auto status = require_registration(fep_aoa);
        status != StatusCode::SUCCESS) return status;

    FDRParameter fep_pitch = {
        FEPFDRParameters::FEP_AIRCRAFT_PITCH,
        "FEP Aircraft Pitch",
        "degrees",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_16HZ,
        -90.0f, 90.0f, 0.1f, 12, true,
        "DR-FEP-03", "Direct measurement", true
    };
    if (const auto status = require_registration(fep_pitch);
        status != StatusCode::SUCCESS) return status;

    FDRParameter fep_roll = {
        FEPFDRParameters::FEP_AIRCRAFT_ROLL,
        "FEP Aircraft Roll",
        "degrees",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_16HZ,
        -180.0f, 180.0f, 0.1f, 12, true,
        "DR-FEP-03", "Direct measurement", true
    };
    if (const auto status = require_registration(fep_roll);
        status != StatusCode::SUCCESS) return status;

    FDRParameter fep_heading = {
        FEPFDRParameters::FEP_AIRCRAFT_HEADING,
        "FEP Aircraft Heading",
        "degrees",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ,
        0.0f, 360.0f, 0.5f, 12, false,
        "DR-FEP-03", "Direct measurement", true
    };
    if (const auto status = require_registration(fep_heading);
        status != StatusCode::SUCCESS) return status;

    FDRParameter fep_load_factor = {
        FEPFDRParameters::FEP_AIRCRAFT_LOAD_FACTOR,
        "FEP Aircraft Load Factor",
        "g",
        FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_16HZ,
        -3.0f, 6.0f, 0.01f, 12, true,
        "DR-FEP-03", "Direct measurement", true
    };
    if (const auto status = require_registration(fep_load_factor);
        status != StatusCode::SUCCESS) return status;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "Registered FEP parameters with Flight Data Recorder");

    return StatusCode::SUCCESS;
}

StatusCode FEPFlightDataLogger::recordProtectionActivation(
    FEPEngagementType engagement_type,
    const AircraftState& aircraft_state,
    const ControlCommands& original_commands,
    LimitType limit_type,
    double limit_value,
    double current_value) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!fdr_interface_->isHealthy()) {
        recording_error_count_++;
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_activation_logging) {
        return StatusCode::OK;
    }

    std::string event_key = std::string(FEPEventTypes::ENVELOPE_PROTECTION_ACTIVATED) +
                           "_" + engagementTypeToString(engagement_type);

    if (!shouldLogEvent(event_key)) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // Build event description
    std::ostringstream description;
    description << "FEP protection activated: " << engagementTypeToString(engagement_type)
                << " for " << limitTypeToString(limit_type)
                << " (current=" << std::fixed << std::setprecision(2) << current_value
                << ", limit=" << limit_value << ")";

    // Build metadata with aircraft state per DR-FEP-03
    std::map<std::string, std::string> metadata = buildAircraftStateMetadata(aircraft_state);
    metadata["engagement_type"] = engagementTypeToString(engagement_type);
    metadata["limit_type"] = limitTypeToString(limit_type);
    metadata["limit_value"] = std::to_string(limit_value);
    metadata["current_value"] = std::to_string(current_value);
    metadata["violation_magnitude"] = std::to_string(std::abs(current_value - limit_value));
    metadata["violation_percent"] = std::to_string((current_value / limit_value - 1.0) * 100.0);
    const auto event_timestamp_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    metadata["event_timestamp_unix_ms"] = std::to_string(event_timestamp_ms);

    // Add original control commands
    auto cmd_metadata = buildControlCommandMetadata(original_commands);
    metadata.insert(cmd_metadata.begin(), cmd_metadata.end());

    // Record event to FDR
    StatusCode status = fdr_interface_->recordEvent(
        FEPEventTypes::ENVELOPE_PROTECTION_ACTIVATED,
        description.str(),
        config_.activation_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        activation_count_++;
        last_event_times_[event_key] = std::chrono::steady_clock::now();

        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "DR-FEP-03: Recorded FEP activation to FDR: " + description.str());

        // Also record aircraft state parameters
        if (config_.enable_aircraft_state_logging) {
            recordAircraftStateParameters(aircraft_state);
        }

        // Record discrete parameters
        if (config_.enable_parameter_logging) {
            fdr_interface_->recordParameter(FEPFDRParameters::FEP_ACTIVATION_EVENT, 1.0);
            fdr_interface_->recordParameter(
                FEPFDRParameters::FEP_PROTECTION_TYPE,
                static_cast<double>(engagement_type));
            fdr_interface_->recordParameter(FEPFDRParameters::FEP_LIMIT_VALUE, limit_value);
            fdr_interface_->recordParameter(FEPFDRParameters::FEP_CURRENT_VALUE, current_value);
            fdr_interface_->recordParameter(
                FEPFDRParameters::FEP_VIOLATION_MAGNITUDE,
                std::abs(current_value - limit_value));
        }
    } else {
        recording_error_count_++;
        healthy_ = false;
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Failed to record FEP activation to FDR: status=" +
                    std::to_string(static_cast<int>(status)));
    }

    return status;
}

StatusCode FEPFlightDataLogger::recordControlOverride(
    const ControlCommands& original_commands,
    const ControlCommands& protected_commands,
    const AircraftState& aircraft_state) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_activation_logging) {
        return StatusCode::OK;
    }

    if (!shouldLogEvent(FEPEventTypes::OVERRIDE_APPLIED)) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // Calculate override magnitudes
    double elevator_override = protected_commands.elevator - original_commands.elevator;
    double aileron_override = protected_commands.aileron - original_commands.aileron;
    double rudder_override = protected_commands.rudder - original_commands.rudder;
    double total_override = std::abs(elevator_override) +
                           std::abs(aileron_override) +
                           std::abs(rudder_override);

    // Only log if there is meaningful override
    if (total_override < 0.001) {
        return StatusCode::OK;
    }

    std::ostringstream description;
    description << "FEP control override applied: elevator=" << std::fixed << std::setprecision(2)
                << elevator_override << " deg, aileron=" << aileron_override
                << " deg, rudder=" << rudder_override << " deg";

    std::map<std::string, std::string> metadata = buildAircraftStateMetadata(aircraft_state);
    metadata["original_elevator"] = std::to_string(original_commands.elevator);
    metadata["original_aileron"] = std::to_string(original_commands.aileron);
    metadata["original_rudder"] = std::to_string(original_commands.rudder);
    metadata["protected_elevator"] = std::to_string(protected_commands.elevator);
    metadata["protected_aileron"] = std::to_string(protected_commands.aileron);
    metadata["protected_rudder"] = std::to_string(protected_commands.rudder);
    metadata["elevator_override"] = std::to_string(elevator_override);
    metadata["aileron_override"] = std::to_string(aileron_override);
    metadata["rudder_override"] = std::to_string(rudder_override);
    metadata["total_override_magnitude"] = std::to_string(total_override);

    StatusCode status = fdr_interface_->recordEvent(
        FEPEventTypes::OVERRIDE_APPLIED,
        description.str(),
        config_.activation_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        override_count_++;
        last_event_times_[FEPEventTypes::OVERRIDE_APPLIED] = std::chrono::steady_clock::now();

        // Record override parameters
        if (config_.enable_parameter_logging) {
            fdr_interface_->recordParameter(
                FEPFDRParameters::FEP_OVERRIDE_ELEVATOR, elevator_override);
            fdr_interface_->recordParameter(
                FEPFDRParameters::FEP_OVERRIDE_AILERON, aileron_override);
            fdr_interface_->recordParameter(
                FEPFDRParameters::FEP_OVERRIDE_RUDDER, rudder_override);
        }

        AP_LOG_DEBUG(Subsystem::ENVELOPE_PROTECTION,
                    "DR-FEP-03: Recorded FEP control override to FDR");
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode FEPFlightDataLogger::recordProtectionDeactivation(
    FEPEngagementType engagement_type,
    const AircraftState& aircraft_state,
    bool successful,
    uint32_t recovery_time_ms) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_activation_logging) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream description;
    description << "FEP protection deactivated: " << engagementTypeToString(engagement_type)
                << " recovery " << (successful ? "successful" : "FAILED")
                << " in " << recovery_time_ms << " ms";

    std::map<std::string, std::string> metadata = buildAircraftStateMetadata(aircraft_state);
    metadata["engagement_type"] = engagementTypeToString(engagement_type);
    metadata["recovery_successful"] = successful ? "true" : "false";
    metadata["recovery_time_ms"] = std::to_string(recovery_time_ms);
    metadata["meets_5s_requirement"] = (recovery_time_ms <= 5000) ? "true" : "false";

    StatusCode status = fdr_interface_->recordEvent(
        FEPEventTypes::ENVELOPE_PROTECTION_DEACTIVATED,
        description.str(),
        config_.recovery_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        recovery_count_++;

        // Record recovery time parameter
        if (config_.enable_parameter_logging) {
            fdr_interface_->recordParameter(FEPFDRParameters::FEP_ACTIVATION_EVENT, 0.0);
            fdr_interface_->recordParameter(
                FEPFDRParameters::FEP_RECOVERY_TIME, static_cast<double>(recovery_time_ms));
        }

        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "DR-FEP-03: Recorded FEP deactivation to FDR: recovery in " +
                   std::to_string(recovery_time_ms) + " ms");
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode FEPFlightDataLogger::recordLimitViolation(
    LimitType limit_type,
    double limit_value,
    double violation_value,
    const AircraftState& aircraft_state) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_activation_logging) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream description;
    description << "FEP limit violation detected: " << limitTypeToString(limit_type)
                << " exceeded (value=" << std::fixed << std::setprecision(2) << violation_value
                << ", limit=" << limit_value << ")";

    std::map<std::string, std::string> metadata = buildAircraftStateMetadata(aircraft_state);
    metadata["limit_type"] = limitTypeToString(limit_type);
    metadata["limit_value"] = std::to_string(limit_value);
    metadata["violation_value"] = std::to_string(violation_value);
    metadata["violation_magnitude"] = std::to_string(std::abs(violation_value - limit_value));
    metadata["violation_percent"] = std::to_string((violation_value / limit_value - 1.0) * 100.0);

    StatusCode status = fdr_interface_->recordEvent(
        FEPEventTypes::LIMIT_VIOLATION_DETECTED,
        description.str(),
        config_.violation_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        violation_count_++;

        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "DR-FEP-03: Recorded FEP limit violation to FDR: " +
                      limitTypeToString(limit_type));
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode FEPFlightDataLogger::recordTimingCompliance(
    double detection_time_ms,
    double intervention_time_ms,
    double total_response_time_ms,
    bool meets_200ms_requirement) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!config_.enable_timing_logging) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, std::string> metadata;
    metadata["detection_time_ms"] = std::to_string(detection_time_ms);
    metadata["intervention_time_ms"] = std::to_string(intervention_time_ms);
    metadata["total_response_time_ms"] = std::to_string(total_response_time_ms);
    metadata["meets_200ms_requirement"] = meets_200ms_requirement ? "true" : "false";

    std::ostringstream description;
    description << "FEP timing: detection=" << std::fixed << std::setprecision(1)
                << detection_time_ms << "ms, intervention=" << intervention_time_ms
                << "ms, total=" << total_response_time_ms << "ms "
                << (meets_200ms_requirement ? "[COMPLIANT]" : "[VIOLATION]");

    uint8_t severity = meets_200ms_requirement ? 2 : 5;

    if (!meets_200ms_requirement) {
        timing_violation_count_++;
    }

    StatusCode status = fdr_interface_->recordEvent(
        meets_200ms_requirement ? "FEP_TIMING_COMPLIANT" : FEPEventTypes::TIMING_VIOLATION,
        description.str(),
        severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;

        if (config_.enable_parameter_logging) {
            fdr_interface_->recordParameter(
                FEPFDRParameters::FEP_TIMING_COMPLIANCE,
                meets_200ms_requirement ? 1.0 : 0.0);
        }

        if (!meets_200ms_requirement) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "PR-FEP-01: Timing violation recorded to FDR: " +
                        std::to_string(total_response_time_ms) +
                        " ms exceeds 200 ms requirement");
        }
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode FEPFlightDataLogger::recordEngagementEvent(const FEPEngagementEvent& event) {
    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // Build event description
    std::ostringstream description;
    description << "FEP engagement event: " << engagementTypeToString(event.engagement_type)
                << " phase=" << static_cast<int>(event.phase)
                << " successful=" << (event.engagement_successful ? "YES" : "NO")
                << " total_time=" << event.timing_metrics.total_engagement_time_ms << "ms";

    // Build comprehensive metadata from engagement event
    std::map<std::string, std::string> metadata = buildAircraftStateMetadata(
        event.aircraft_state_at_engagement);

    metadata["event_id"] = std::to_string(event.event_id);
    metadata["engagement_type"] = engagementTypeToString(event.engagement_type);
    metadata["phase"] = std::to_string(static_cast<int>(event.phase));
    metadata["successful"] = event.engagement_successful ? "true" : "false";
    metadata["description"] = event.engagement_description;

    // Timing metrics
    metadata["detection_to_warning_ms"] = std::to_string(
        event.timing_metrics.detection_to_warning_ms);
    metadata["warning_to_override_ms"] = std::to_string(
        event.timing_metrics.warning_to_override_ms);
    metadata["override_to_recovery_ms"] = std::to_string(
        event.timing_metrics.override_to_recovery_ms);
    metadata["total_engagement_time_ms"] = std::to_string(
        event.timing_metrics.total_engagement_time_ms);
    metadata["meets_200ms_requirement"] = event.timing_metrics.meets_200ms_requirement ?
        "true" : "false";

    // Violation metrics
    metadata["limit_type"] = limitTypeToString(event.violation_metrics.limit_type);
    metadata["violation_magnitude"] = std::to_string(event.violation_metrics.violation_magnitude);
    metadata["limit_exceeded"] = event.violation_metrics.limit_exceeded ? "true" : "false";
    metadata["recovery_successful"] = event.violation_metrics.recovery_successful ? "true" : "false";
    metadata["recovery_time_seconds"] = std::to_string(event.violation_metrics.recovery_time_seconds);

    // Override metrics
    metadata["elevator_override_magnitude"] = std::to_string(
        event.override_metrics.elevator_override_magnitude);
    metadata["aileron_override_magnitude"] = std::to_string(
        event.override_metrics.aileron_override_magnitude);
    metadata["rudder_override_magnitude"] = std::to_string(
        event.override_metrics.rudder_override_magnitude);
    metadata["total_override_authority"] = std::to_string(
        event.override_metrics.total_override_authority);

    // Accuracy metrics
    metadata["aoa_accuracy_error_degrees"] = std::to_string(
        event.accuracy_metrics.aoa_accuracy_error_degrees);
    metadata["meets_accuracy_requirements"] = event.accuracy_metrics.meets_accuracy_requirements ?
        "true" : "false";

    // Record to FDR
    StatusCode status = fdr_interface_->recordEvent(
        FEPEventTypes::ENVELOPE_PROTECTION_ACTIVATED,
        description.str(),
        event.engagement_successful ? config_.recovery_severity : config_.violation_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        activation_count_++;

        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "DR-FEP-03: Recorded complete FEP engagement event to FDR: event_id=" +
                   std::to_string(event.event_id));
    } else {
        recording_error_count_++;
    }

    // Record certification data for the engagement
    if (config_.enable_certification_logging) {
        FDRCertificationData cert_data;
        cert_data.test_id = "FEP_ENGAGEMENT_" + std::to_string(event.event_id);
        cert_data.test_phase = "FLIGHT";
        cert_data.start_time = event.timing_metrics.detection_time;
        cert_data.end_time = event.timing_metrics.recovery_time;
        cert_data.test_passed = event.engagement_successful &&
                               event.timing_metrics.meets_200ms_requirement;
        cert_data.certification_level = "DAL_A";
        cert_data.approver = "FEP_AUTOMATED_VALIDATION";

        cert_data.pass_criteria.push_back("Response time <= 200ms");
        cert_data.pass_criteria.push_back("Recovery within 5 seconds");
        cert_data.pass_criteria.push_back("AoA accuracy +/- 0.5 degrees");

        cert_data.results["total_response_time_ms"] =
            static_cast<double>(event.timing_metrics.total_engagement_time_ms);
        cert_data.results["recovery_time_seconds"] = event.violation_metrics.recovery_time_seconds;
        cert_data.results["aoa_accuracy_error"] = event.accuracy_metrics.aoa_accuracy_error_degrees;

        fdr_interface_->recordCertificationData(cert_data);
    }

    return status;
}

StatusCode FEPFlightDataLogger::recordCertificationTest(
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
    cert_data.certification_level = "DAL_A";
    cert_data.approver = "FEP_TEST_FRAMEWORK";
    cert_data.results = test_results;

    StatusCode status = fdr_interface_->recordCertificationData(cert_data);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "Recorded FEP certification test to FDR: " + test_id +
                   " result=" + (test_passed ? "PASS" : "FAIL"));
    } else {
        recording_error_count_++;
    }

    return status;
}

StatusCode FEPFlightDataLogger::recordDegradedModeEntry(
    const std::string& reason,
    const std::vector<std::string>& failed_sensors) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream description;
    description << "FEP entering degraded mode: " << reason;
    if (!failed_sensors.empty()) {
        description << " (failed sensors: ";
        for (size_t i = 0; i < failed_sensors.size(); ++i) {
            if (i > 0) description << ", ";
            description << failed_sensors[i];
        }
        description << ")";
    }

    std::map<std::string, std::string> metadata;
    metadata["reason"] = reason;
    metadata["failed_sensor_count"] = std::to_string(failed_sensors.size());
    for (size_t i = 0; i < failed_sensors.size(); ++i) {
        metadata["failed_sensor_" + std::to_string(i)] = failed_sensors[i];
    }

    StatusCode status = fdr_interface_->recordEvent(
        FEPEventTypes::DEGRADED_MODE_ENTRY,
        description.str(),
        config_.violation_severity,
        metadata);

    if (status == StatusCode::SUCCESS) {
        recorded_event_count_++;
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "SR-FEP-06: Recorded FEP degraded mode entry to FDR: " + reason);
    } else {
        recording_error_count_++;
    }

    return status;
}

bool FEPFlightDataLogger::isHealthy() const {
    return initialized_ && healthy_ && fdr_interface_ && fdr_interface_->isHealthy();
}

uint64_t FEPFlightDataLogger::getRecordedEventCount() const {
    return recorded_event_count_;
}

uint64_t FEPFlightDataLogger::getRecordingErrorCount() const {
    return recording_error_count_;
}

std::string FEPFlightDataLogger::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "\n========== DR-FEP-03 COMPLIANCE REPORT ==========\n";
    report << "Flight Envelope Protection Persistent Logging Status\n\n";

    auto now = std::chrono::steady_clock::now();
    auto runtime = std::chrono::duration_cast<std::chrono::seconds>(
        now - initialization_time_).count();

    report << "RUNTIME STATISTICS:\n";
    report << "  Logger Initialized: " << (initialized_ ? "YES" : "NO") << "\n";
    report << "  Logger Healthy: " << (healthy_ ? "YES" : "NO") << "\n";
    report << "  Runtime: " << runtime << " seconds\n\n";

    report << "EVENT RECORDING STATISTICS:\n";
    report << "  Total Events Recorded: " << recorded_event_count_.load() << "\n";
    report << "  Recording Errors: " << recording_error_count_.load() << "\n";
    report << "  Protection Activations: " << activation_count_.load() << "\n";
    report << "  Limit Violations: " << violation_count_.load() << "\n";
    report << "  Control Overrides: " << override_count_.load() << "\n";
    report << "  Successful Recoveries: " << recovery_count_.load() << "\n";
    report << "  Timing Violations: " << timing_violation_count_.load() << "\n\n";

    double error_rate = (recorded_event_count_ > 0) ?
        (static_cast<double>(recording_error_count_) / recorded_event_count_ * 100.0) : 0.0;

    report << "DR-FEP-03 COMPLIANCE STATUS:\n";
    report << "  Activation Logging: " << (activation_count_ > 0 ? "ACTIVE" : "PENDING") << "\n";
    report << "  Aircraft State Logging: " << (config_.enable_aircraft_state_logging ? "ENABLED" : "DISABLED") << "\n";
    report << "  Timestamp Recording: ENABLED\n";
    report << "  Recording Error Rate: " << std::fixed << std::setprecision(2)
           << error_rate << "%\n";
    report << "  Overall Compliance: " << (error_rate < 1.0 ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

    report << "\n========== END REPORT ==========\n";

    return report.str();
}

std::string FEPFlightDataLogger::engagementTypeToString(FEPEngagementType type) const {
    switch (type) {
        case FEPEngagementType::AIRSPEED_PROTECTION:
            return "AIRSPEED_PROTECTION";
        case FEPEngagementType::AOA_PROTECTION:
            return "AOA_PROTECTION";
        case FEPEngagementType::BANK_ANGLE_PROTECTION:
            return "BANK_ANGLE_PROTECTION";
        case FEPEngagementType::PITCH_ANGLE_PROTECTION:
            return "PITCH_ANGLE_PROTECTION";
        case FEPEngagementType::LOAD_FACTOR_PROTECTION:
            return "LOAD_FACTOR_PROTECTION";
        case FEPEngagementType::OVERSPEED_PREVENTION:
            return "OVERSPEED_PREVENTION";
        case FEPEngagementType::STALL_PREVENTION:
            return "STALL_PREVENTION";
        default:
            return "UNKNOWN";
    }
}

std::string FEPFlightDataLogger::limitTypeToString(LimitType type) const {
    switch (type) {
        case LimitType::MIN_SPEED:
            return "MIN_SPEED";
        case LimitType::MAX_SPEED:
            return "MAX_SPEED";
        case LimitType::MAX_AOA:
            return "MAX_AOA";
        case LimitType::MIN_AOA:
            return "MIN_AOA";
        case LimitType::MAX_BANK_ANGLE:
            return "MAX_BANK_ANGLE";
        case LimitType::MAX_PITCH_UP:
            return "MAX_PITCH_UP";
        case LimitType::MAX_PITCH_DOWN:
            return "MAX_PITCH_DOWN";
        case LimitType::MAX_LOAD_FACTOR:
            return "MAX_LOAD_FACTOR";
        case LimitType::MIN_LOAD_FACTOR:
            return "MIN_LOAD_FACTOR";
        default:
            return "UNKNOWN";
    }
}

std::map<std::string, std::string> FEPFlightDataLogger::buildAircraftStateMetadata(
    const AircraftState& state) const {

    std::map<std::string, std::string> metadata;

    metadata["airspeed_kts"] = std::to_string(state.airspeed);
    metadata["altitude_ft"] = std::to_string(state.altitude);
    metadata["angle_of_attack_deg"] = std::to_string(state.angle_of_attack);
    metadata["pitch_deg"] = std::to_string(state.attitude.pitch);
    metadata["roll_deg"] = std::to_string(state.attitude.roll);
    metadata["heading_deg"] = std::to_string(state.attitude.yaw);
    metadata["vertical_speed_fpm"] = std::to_string(state.vertical_speed);
    metadata["load_factor_g"] = std::to_string(state.load_factor_g);
    metadata["mach_number"] = std::to_string(state.mach_number);

    // Flight phase and configuration
    metadata["flight_phase"] = std::to_string(static_cast<int>(state.flight_phase));
    metadata["flaps_extended"] = state.flaps_extended ? "true" : "false";
    metadata["gear_extended"] = state.gear_extended ? "true" : "false";

    return metadata;
}

std::map<std::string, std::string> FEPFlightDataLogger::buildControlCommandMetadata(
    const ControlCommands& commands) const {

    std::map<std::string, std::string> metadata;

    metadata["cmd_elevator_deg"] = std::to_string(commands.elevator);
    metadata["cmd_aileron_deg"] = std::to_string(commands.aileron);
    metadata["cmd_rudder_deg"] = std::to_string(commands.rudder);
    metadata["cmd_throttle"] = std::to_string(commands.throttle);

    return metadata;
}

bool FEPFlightDataLogger::shouldLogEvent(const std::string& event_type) const {
    auto now = std::chrono::steady_clock::now();

    auto it = last_event_times_.find(event_type);
    if (it == last_event_times_.end()) {
        return true;
    }

    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - it->second).count();

    return elapsed >= config_.min_event_interval_ms;
}

StatusCode FEPFlightDataLogger::recordAircraftStateParameters(const AircraftState& state) {
    if (!fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    std::map<uint16_t, double> parameters;
    parameters[FEPFDRParameters::FEP_AIRCRAFT_AIRSPEED] = state.airspeed;
    parameters[FEPFDRParameters::FEP_AIRCRAFT_ALTITUDE] = state.altitude;
    parameters[FEPFDRParameters::FEP_AIRCRAFT_AOA] = state.angle_of_attack;
    parameters[FEPFDRParameters::FEP_AIRCRAFT_PITCH] = state.attitude.pitch;
    parameters[FEPFDRParameters::FEP_AIRCRAFT_ROLL] = state.attitude.roll;
    parameters[FEPFDRParameters::FEP_AIRCRAFT_HEADING] = state.attitude.yaw;
    parameters[FEPFDRParameters::FEP_AIRCRAFT_LOAD_FACTOR] = state.load_factor_g;

    return fdr_interface_->recordParameters(parameters);
}

std::unique_ptr<FEPFlightDataLogger> createFEPFlightDataLogger(
    std::shared_ptr<FlightDataRecorderInterface> fdr_interface) {

    auto logger = std::make_unique<FEPFlightDataLogger>(fdr_interface);
    return logger;
}

} // namespace ap
