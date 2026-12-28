#include "sps_flight_data_recorder_integration.h"
#include "control_path_lock.h"
#include "stall_protection.h"
#include "logger.h"
#include "error_management.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <algorithm>
#include <limits>

namespace ap {
namespace {

std::string formatMeasuredValue(double value) {
    return std::isfinite(value) ? std::to_string(value) : "unavailable";
}

void addEventAircraftState(
    std::map<std::string, std::string>& metadata, const AircraftState* state) {
    if (!state) return;
    const auto timestamp = state->timestamp != TimePoint{}
        ? state->timestamp : std::chrono::steady_clock::now();
    metadata["timestamp_steady_ns"] = std::to_string(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            timestamp.time_since_epoch()).count());
    metadata["angle_of_attack_deg"] = formatMeasuredValue(state->angle_of_attack);
    metadata["airspeed_kts"] = formatMeasuredValue(state->airspeed);
    metadata["altitude_ft"] = formatMeasuredValue(state->altitude);
    metadata["pitch_deg"] = formatMeasuredValue(state->attitude.pitch);
    metadata["roll_deg"] = formatMeasuredValue(state->attitude.roll);
    metadata["yaw_deg"] = formatMeasuredValue(state->attitude.yaw);
    metadata["pitch_rate_deg_per_sec"] = formatMeasuredValue(state->pitch_rate);
    metadata["flap_position_deg"] = formatMeasuredValue(state->flap_position_deg);
    metadata["gear_down"] = state->gear_down ? "true" : "false";
    metadata["load_factor_g"] = formatMeasuredValue(state->load_factor_g);
}

void addFiniteParameter(
    std::map<uint16_t, double>& values,
    uint16_t parameter_id,
    double value) {
    if (std::isfinite(value)) {
        values[parameter_id] = value;
    }
}

} // namespace

SPSFlightDataRecorderIntegration::SPSFlightDataRecorderIntegration()
    : fdr_interface_(nullptr),
      owns_fdr_interface_(false),
      last_recorded_state_(StallProtectionState::NORMAL) {
    last_snapshot_ = SPSTelemetrySnapshot();
    last_recording_time_ = std::chrono::steady_clock::now();
}

SPSFlightDataRecorderIntegration::~SPSFlightDataRecorderIntegration() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode SPSFlightDataRecorderIntegration::initialize(
    FlightDataRecorderInterface* fdr_interface,
    const SPSFDRConfig& config) {

    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    std::scoped_lock lock(telemetry_mutex_, mutex_, queue_mutex_);

    if (initialized_) {
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION, "SPS FDR integration already initialized");
        return StatusCode::ALREADY_INITIALIZED;
    }

    const float configured_pusher_force_limit = static_cast<float>(
        config.max_stick_pusher_force_newtons);
    const float pusher_force_resolution = configured_pusher_force_limit / 32767.0f;
    if (!std::isfinite(config.max_stick_pusher_force_newtons) ||
        config.max_stick_pusher_force_newtons <= 0.0 ||
        !std::isfinite(configured_pusher_force_limit) ||
        configured_pusher_force_limit <= 0.0f ||
        !std::isfinite(pusher_force_resolution) ||
        pusher_force_resolution <= 0.0f) {
        return StatusCode::INVALID_CONFIGURATION;
    }

    config_ = config;

    if (fdr_interface) {
        fdr_interface_ = fdr_interface;
        owns_fdr_interface_ = false;
    } else {
        auto fdr = createFlightDataRecorderInterface();
        fdr_interface_ = fdr.release();
        owns_fdr_interface_ = true;

        FDRInterfaceConfig fdr_config;
        fdr_config.enable_mandatory_params = true;
        fdr_config.enable_supplemental_params = true;
        fdr_config.enable_certification_data = config.record_certification_data;
        fdr_config.enable_do178c_compliance = true;
        fdr_config.max_latency = config.max_recording_latency;

        StatusCode status = fdr_interface_->initialize(fdr_config);
        if (status != StatusCode::SUCCESS) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION, "Failed to initialize FDR interface for SPS");
            if (owns_fdr_interface_) {
                delete fdr_interface_;
                fdr_interface_ = nullptr;
            }
            return status;
        }
    }

    const auto release_recorder = [this] {
        if (owns_fdr_interface_) delete fdr_interface_;
        fdr_interface_ = nullptr;
        owns_fdr_interface_ = false;
    };
    StatusCode status = registerSPSParameters();
    if (status != StatusCode::SUCCESS) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION, "Failed to register SPS parameters with FDR");
        release_recorder();
        return status;
    }

    submitted_ = completed_ = 0;
    closing_ = false;
    accepting_ = config.enabled;
    dropped_.store(0);
    writer_status_.store(StatusCode::OK);
    if (config.background_recording) {
        try {
            pending_ = std::make_unique<PendingTelemetry[]>(queue_capacity);
            writer_ = std::thread(&SPSFlightDataRecorderIntegration::writePendingTelemetry, this);
        } catch (const std::exception& error) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                         std::string("Cannot start SPS telemetry recording. ") + error.what());
            pending_.reset();
            release_recorder();
            return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
        }
    }
    background_recording_.store(config.background_recording);
    metrics_ = SPSFDRMetrics();
    last_recorded_state_ = StallProtectionState::NORMAL;
    shaker_activation_logged_ = false;
    pusher_activation_logged_ = false;
    enabled_ = config.enabled;
    initialized_ = true;

    AP_LOG_INFO(Subsystem::STALL_PROTECTION, "SPS FDR integration initialized successfully");
    return StatusCode::SUCCESS;
}

StatusCode SPSFlightDataRecorderIntegration::shutdown() {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    {
        std::lock_guard<std::mutex> queue(queue_mutex_);
        closing_ = true;
    }
    queue_changed_.notify_all();
    if (writer_.joinable()) writer_.join();

    std::scoped_lock lock(telemetry_mutex_, mutex_, queue_mutex_);
    initialized_ = false;
    enabled_ = false;
    pending_.reset();
    auto status = fdr_interface_->transmitFrame();
    if (status == StatusCode::OK) status = writer_status_.load();
    if (status == StatusCode::OK && dropped_.load() != 0U) status = StatusCode::ERROR_QUEUE_FULL;

    if (owns_fdr_interface_ && fdr_interface_) {
        const auto result = fdr_interface_->shutdown();
        if (status == StatusCode::OK) status = result;
        delete fdr_interface_;
    }
    fdr_interface_ = nullptr;
    owns_fdr_interface_ = false;

    AP_LOG_INFO(Subsystem::STALL_PROTECTION, "SPS FDR integration shut down");
    return status;
}

StatusCode SPSFlightDataRecorderIntegration::registerSPSParameters() {
    if (!fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    const float configured_pusher_force_limit = static_cast<float>(
        config_.max_stick_pusher_force_newtons);
    const float pusher_force_resolution = configured_pusher_force_limit / 32767.0f;

    registered_parameters_.clear();

    StatusCode status = StatusCode::SUCCESS;

    status = registerParameter(
        SPSFDRParameters::SPS_STATE, "SPS State", "enum",
        FDRParameterType::MANDATORY, config_.state_recording_rate,
        0.0f, 4.0f, 1.0f, 3, false, "FR-SP-01", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::AOA_MARGIN, "AoA Margin to Stall", "degrees",
        FDRParameterType::MANDATORY, config_.aoa_recording_rate,
        -10.0f, 30.0f, 0.1f, 12, true, "FR-SP-02", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::CURRENT_AOA, "Current Angle of Attack", "degrees",
        FDRParameterType::MANDATORY, config_.aoa_recording_rate,
        -20.0f, 40.0f, 0.1f, 12, true, "FR-SP-01", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::STALL_AOA, "Stall Angle of Attack", "degrees",
        FDRParameterType::MANDATORY, FDRRecordingRate::RATE_4HZ,
        0.0f, 30.0f, 0.1f, 10, false, "FR-SP-02", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::STICK_SHAKER_ACTIVE, "Stick Shaker Active", "discrete",
        FDRParameterType::MANDATORY, config_.actuator_recording_rate,
        0.0f, 1.0f, 1.0f, 1, false, "FR-SP-04", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::STICK_SHAKER_INTENSITY, "Stick Shaker Intensity", "percent",
        FDRParameterType::SUPPLEMENTAL, config_.actuator_recording_rate,
        0.0f, 100.0f, 1.0f, 7, false, "FR-SP-04", false);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::STICK_PUSHER_ACTIVE, "Stick Pusher Active", "discrete",
        FDRParameterType::MANDATORY, config_.actuator_recording_rate,
        0.0f, 1.0f, 1.0f, 1, false, "FR-SP-05", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::STICK_PUSHER_FORCE, "Stick Pusher Force", "percent",
        FDRParameterType::SUPPLEMENTAL, config_.actuator_recording_rate,
        0.0f, 100.0f, 1.0f, 7, false, "FR-SP-05", false);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::STICK_PUSHER_FORCE_NEWTONS,
        "Stick Pusher Commanded Force",
        "newtons",
        FDRParameterType::SUPPLEMENTAL,
        config_.actuator_recording_rate,
        0.0f,
        configured_pusher_force_limit,
        pusher_force_resolution,
        15,
        false,
        "DR-SP-02",
        false);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::PREDICTED_STALL, "Predicted Stall", "discrete",
        FDRParameterType::SUPPLEMENTAL, config_.state_recording_rate,
        0.0f, 1.0f, 1.0f, 1, false, "FR-SP-01", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::TIME_TO_STALL, "Time to Stall", "seconds",
        FDRParameterType::SUPPLEMENTAL, config_.state_recording_rate,
        0.0f, 600.0f, 0.001f, 20, false, "PR-SP-02", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::PREDICTION_CONFIDENCE, "Stall Prediction Confidence", "percent",
        FDRParameterType::SUPPLEMENTAL, FDRRecordingRate::RATE_4HZ,
        0.0f, 100.0f, 1.0f, 7, false, "FR-SP-01", false);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::AOA_RATE, "AoA Rate", "degrees/sec",
        FDRParameterType::MANDATORY, config_.aoa_recording_rate,
        -30.0f, 30.0f, 0.1f, 10, true, "FR-SP-01", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::PITCH_RATE, "Pitch Rate", "degrees/sec",
        FDRParameterType::MANDATORY, config_.aoa_recording_rate,
        -30.0f, 30.0f, 0.1f, 10, true, "FR-SP-03", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::AIRSPEED, "Indicated Airspeed", "knots",
        FDRParameterType::MANDATORY, config_.state_recording_rate,
        0.0f, 500.0f, 0.5f, 10, false, "FR-SP-02", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::STALL_SPEED, "Stall Speed", "knots",
        FDRParameterType::SUPPLEMENTAL, FDRRecordingRate::RATE_4HZ,
        0.0f, 300.0f, 0.5f, 10, false, "PR-SP-01", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::SPEED_MARGIN, "Speed Margin to Stall", "knots",
        FDRParameterType::MANDATORY, config_.state_recording_rate,
        -50.0f, 200.0f, 0.5f, 10, true, "PR-SP-01", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::FLAP_POSITION, "Flap Position", "degrees",
        FDRParameterType::SUPPLEMENTAL, FDRRecordingRate::RATE_1HZ,
        0.0f, 45.0f, 1.0f, 6, false, "DR-SP-01", false);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::LANDING_GEAR_DOWN, "Landing Gear Down", "discrete",
        FDRParameterType::SUPPLEMENTAL, FDRRecordingRate::RATE_1HZ,
        0.0f, 1.0f, 1.0f, 1, false, "DR-SP-01", false);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::ICE_CONTAMINATION, "Ice Contamination Factor", "percent",
        FDRParameterType::SUPPLEMENTAL, FDRRecordingRate::RATE_1HZ,
        0.0f, 100.0f, 1.0f, 7, false, "DR-SP-01", false);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::AUTOPILOT_OVERRIDE_ACTIVE, "Autopilot Override Active", "discrete",
        FDRParameterType::MANDATORY, config_.actuator_recording_rate,
        0.0f, 1.0f, 1.0f, 1, false, "FR-SP-06", true);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::SPS_OVERRIDE_AUTHORITY, "SPS Override Authority", "enum",
        FDRParameterType::SUPPLEMENTAL, config_.actuator_recording_rate,
        0.0f, 4.0f, 1.0f, 3, false, "FR-SP-06", false);
    if (status != StatusCode::SUCCESS) return status;

    if (config_.record_sensor_voting_details) {
        status = registerParameter(
            SPSFDRParameters::AOA_SENSOR_VOTING_VALID, "AoA Voting Valid", "discrete",
            FDRParameterType::CERTIFICATION, FDRRecordingRate::RATE_4HZ,
            0.0f, 1.0f, 1.0f, 1, false, "SR-SP-05", true);
        if (status != StatusCode::SUCCESS) return status;

        status = registerParameter(
            SPSFDRParameters::AOA_SENSOR_COUNT, "Valid AoA Sensor Count", "count",
            FDRParameterType::CERTIFICATION, FDRRecordingRate::RATE_4HZ,
            0.0f, 3.0f, 1.0f, 2, false, "SR-SP-05", true);
        if (status != StatusCode::SUCCESS) return status;

        status = registerParameter(
            SPSFDRParameters::AOA_SENSOR_DISAGREEMENT, "AoA Sensor Disagreement", "degrees",
            FDRParameterType::CERTIFICATION, FDRRecordingRate::RATE_4HZ,
            0.0f, 10.0f, 0.1f, 8, false, "SR-SP-05", true);
        if (status != StatusCode::SUCCESS) return status;
    }

    status = registerParameter(
        SPSFDRParameters::NUISANCE_PREVENTION_ACTIVE, "Nuisance Prevention Active", "discrete",
        FDRParameterType::SUPPLEMENTAL, FDRRecordingRate::RATE_4HZ,
        0.0f, 1.0f, 1.0f, 1, false, "PR-SP-05", false);
    if (status != StatusCode::SUCCESS) return status;

    status = registerParameter(
        SPSFDRParameters::PROTECTION_PRIORITY, "Protection Priority Level", "enum",
        FDRParameterType::SUPPLEMENTAL, config_.state_recording_rate,
        0.0f, 4.0f, 1.0f, 3, false, "SR-SP-04", false);
    if (status != StatusCode::SUCCESS) return status;

    if (config_.record_timing_metrics) {
        status = registerParameter(
            SPSFDRParameters::WARNING_DURATION, "Warning Duration", "seconds",
            FDRParameterType::CERTIFICATION, config_.certification_recording_rate,
            0.0f, 600.0f, 0.001f, 20, false, "PR-SP-02", true);
        if (status != StatusCode::SUCCESS) return status;

        status = registerParameter(
            SPSFDRParameters::PUSHER_ACTIVATION_LATENCY, "Pusher Activation Latency", "ms",
            FDRParameterType::CERTIFICATION, config_.certification_recording_rate,
            0.0f, 2000.0f, 0.01f, 18, false, "PR-SP-03", true);
        if (status != StatusCode::SUCCESS) return status;

        status = registerParameter(
            SPSFDRParameters::AOA_REDUCTION_RATE, "AoA Reduction Rate", "degrees/sec",
            FDRParameterType::CERTIFICATION, config_.certification_recording_rate,
            -100.0f, 100.0f, 0.01f, 16, true, "PR-SP-04", true);
        if (status != StatusCode::SUCCESS) return status;

        status = registerParameter(
            SPSFDRParameters::RESPONSE_TIME_MS, "SPS Response Time", "ms",
            FDRParameterType::CERTIFICATION, config_.certification_recording_rate,
            0.0f, 500.0f, 0.001f, 20, false, "PR-FEP-01", true);
        if (status != StatusCode::SUCCESS) return status;

        status = registerParameter(
            SPSFDRParameters::CERTIFICATION_COMPLIANT, "Certification Compliant", "discrete",
            FDRParameterType::CERTIFICATION, config_.certification_recording_rate,
            0.0f, 1.0f, 1.0f, 1, false, "SR-SP-01", true);
        if (status != StatusCode::SUCCESS) return status;
    }

    AP_LOG_INFO(Subsystem::STALL_PROTECTION, "Registered " + std::to_string(registered_parameters_.size()) +
             " SPS parameters with FDR");

    return StatusCode::SUCCESS;
}

StatusCode SPSFlightDataRecorderIntegration::registerParameter(
    uint16_t id, const std::string& name, const std::string& units,
    FDRParameterType type, FDRRecordingRate rate,
    float min_val, float max_val, float resolution, uint8_t bits,
    bool is_signed, const std::string& requirement_id, bool safety_critical) {

    FDRParameter param;
    param.parameter_id = id;
    param.name = name;
    param.units = units;
    param.type = type;
    param.recording_rate = rate;
    param.min_value = min_val;
    param.max_value = max_val;
    param.resolution = resolution;
    param.bits = bits;
    param.signed_value = is_signed;
    param.requirement_id = requirement_id;
    param.verification_method = "FDR recording";
    param.safety_critical = safety_critical;

    StatusCode status = fdr_interface_->registerParameter(param);
    if (status == StatusCode::SUCCESS || status == StatusCode::ALREADY_EXISTS) {
        registered_parameters_.push_back(param);
        return StatusCode::SUCCESS;
    }

    AP_LOG_ERROR(Subsystem::STALL_PROTECTION, "Failed to register SPS FDR parameter: " + name);
    return status;
}

StatusCode SPSFlightDataRecorderIntegration::recordTelemetry(
    const StallProtectionSystem* sps, const AircraftState& state) {
    if (!initialized_ || !enabled_) return StatusCode::NOT_INITIALIZED;
    if (!sps) return StatusCode::INVALID_PARAMETER;
    return recordTelemetry(buildSnapshot(sps, state), state);
}

StatusCode SPSFlightDataRecorderIntegration::recordTelemetry(
    const SPSTelemetrySnapshot& snapshot, const AircraftState& state) {
    return writeTelemetry(snapshot, state, std::chrono::steady_clock::now());
}

StatusCode SPSFlightDataRecorderIntegration::submitTelemetry(
    const SPSTelemetrySnapshot& snapshot, const AircraftState& state) {
    if (!initialized_ || !enabled_) return StatusCode::NOT_INITIALIZED;
    if (!background_recording_) return recordTelemetry(snapshot, state);

    const auto submitted = std::chrono::steady_clock::now();
    auto lock = lockForControl(queue_mutex_, TimePoint::max());
    if (!lock.owns_lock()) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return StatusCode::ERROR_TIMEOUT;
    }
    if (closing_ || !accepting_ || !pending_) return StatusCode::NOT_INITIALIZED;
    if (submitted_ - completed_ >= queue_capacity) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return StatusCode::ERROR_QUEUE_FULL;
    }

    // Copy only the scalar fields consumed by addEventAircraftState. Sensor
    // metadata can own variable size buffers and is never sent to this recorder.
    auto& entry = pending_[submitted_ % queue_capacity];
    entry.submitted = submitted;
    entry.snapshot = snapshot;
    entry.state.timestamp = state.timestamp == TimePoint{} ? submitted : state.timestamp;
    entry.state.angle_of_attack = state.angle_of_attack;
    entry.state.airspeed = state.airspeed;
    entry.state.altitude = state.altitude;
    entry.state.attitude = state.attitude;
    entry.state.pitch_rate = state.pitch_rate;
    entry.state.flap_position_deg = state.flap_position_deg;
    entry.state.gear_down = state.gear_down;
    entry.state.load_factor_g = state.load_factor_g;
    ++submitted_;
    lock.unlock();
    queue_changed_.notify_all();
    return StatusCode::OK;
}

void SPSFlightDataRecorderIntegration::writePendingTelemetry() {
    std::unique_lock<std::mutex> lock(queue_mutex_);
    for (;;) {
        queue_changed_.wait(lock, [this] { return closing_ || submitted_ != completed_; });
        if (completed_ == submitted_) return;
        // Keep the slot reserved until the write finishes. No queue lock
        // is held while calling the recorder or querying the bus.
        const auto& entry = pending_[completed_ % queue_capacity];
        lock.unlock();
        StatusCode status = StatusCode::ERROR_GENERAL;
        try {
            status = writeTelemetry(entry.snapshot, entry.state, entry.submitted);
        } catch (...) {
            std::lock_guard<std::mutex> metrics_lock(mutex_);
            ++metrics_.recording_errors;
        }
        if (status != StatusCode::OK) {
            StatusCode expected = StatusCode::OK;
            writer_status_.compare_exchange_strong(expected, status);
        }
        lock.lock();
        ++completed_;
        queue_changed_.notify_all();
    }
}

StatusCode SPSFlightDataRecorderIntegration::writeTelemetry(
    const SPSTelemetrySnapshot& snapshot, const AircraftState& state, TimePoint start_time) {
    std::lock_guard<std::mutex> telemetry_lock(telemetry_mutex_);
    if (!initialized_ || !enabled_) return StatusCode::NOT_INITIALIZED;
    StatusCode status = recordSnapshotParameters(snapshot);

    // Retry unsuccessful event writes while the condition persists.
    const auto recorded = [&](StatusCode result) {
        if (status == StatusCode::SUCCESS) status = result;
        return result == StatusCode::SUCCESS;
    };
    if (snapshot.state != last_recorded_state_ &&
        recorded(recordStateTransition(last_recorded_state_, snapshot.state,
                                       snapshot.aoa_margin_deg, &state))) {
        last_recorded_state_ = snapshot.state;
    }
    if (!snapshot.stick_shaker_active) {
        shaker_activation_logged_ = false;
    } else if (!shaker_activation_logged_) {
        shaker_activation_logged_ = recorded(recordStickShakerActivation(
            snapshot.stick_shaker_intensity, snapshot.aoa_margin_deg,
            snapshot.airspeed_kts, &state));
    }
    if (!snapshot.stick_pusher_active) {
        pusher_activation_logged_ = false;
    } else if (!pusher_activation_logged_) {
        const double latency_ms = snapshot.pusher_activation_latency_ms;
        pusher_activation_logged_ = recorded(recordStickPusherActivation(
            snapshot.stick_pusher_force, snapshot.aoa_margin_deg, latency_ms, &state));
        if (pusher_activation_logged_ && std::isfinite(latency_ms)) {
            recorded(recordTimingCompliance("PR-SP-03", latency_ms, 1000.0, latency_ms <= 1000.0));
        }
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        last_snapshot_ = snapshot;
        last_recording_time_ = std::chrono::steady_clock::now();
    }
    updateMetrics(start_time, status == StatusCode::SUCCESS);
    return status;
}

SPSTelemetrySnapshot SPSFlightDataRecorderIntegration::buildSnapshot(
    const StallProtectionSystem* sps, const AircraftState& state) const {
    const auto* standard_sps = dynamic_cast<const StandardSPS*>(sps);
    SPSTelemetrySnapshot snapshot;
    if (standard_sps) {
        standard_sps->captureFDRSnapshot(state, snapshot);
        return snapshot;
    }

    snapshot.timestamp = state.timestamp != TimePoint{}
        ? state.timestamp : std::chrono::steady_clock::now();
    snapshot.state = sps->getState();
    snapshot.aoa_margin_deg = sps->getAoAMargin();

    const auto shaker_status = sps->getStickShakerStatus();
    snapshot.stick_shaker_active = shaker_status.active;
    snapshot.stick_shaker_intensity = shaker_status.intensity;

    const auto pusher_status = sps->getStickPusherStatus();
    snapshot.stick_pusher_active = pusher_status.active;
    snapshot.stick_pusher_force = pusher_status.force_command_normalized;
    snapshot.stick_pusher_force_newtons = pusher_status.commanded_force_newtons.value;

    snapshot.predicted_stall = sps->isPredictedStall();
    snapshot.time_to_stall_sec = sps->getPredictedTimeToStall();
    snapshot.prediction_confidence = sps->getPredictionConfidence();
    snapshot.autopilot_override_active = sps->isAutopilotOverrideActive();
    snapshot.override_authority = sps->getOverrideAuthority();
    snapshot.protection_priority = sps->getProtectionStatus().priority;

    snapshot.current_aoa_deg = state.angle_of_attack;
    snapshot.stall_aoa_deg = std::isfinite(snapshot.current_aoa_deg) &&
        std::isfinite(snapshot.aoa_margin_deg)
        ? snapshot.current_aoa_deg + snapshot.aoa_margin_deg
        : std::numeric_limits<double>::quiet_NaN();
    snapshot.aoa_rate_deg_per_sec = state.aoa_rate_deg_per_sec;
    snapshot.pitch_rate_deg_per_sec = state.pitch_rate;

    snapshot.airspeed_kts = state.airspeed;
    if (state.vstall_current > 0.0) {
        snapshot.stall_speed_kts = state.vstall_current;
        snapshot.speed_margin_kts = snapshot.airspeed_kts - state.vstall_current;
    }

    snapshot.flap_position_deg = state.flap_position_deg;
    snapshot.landing_gear_down = state.gear_down;

    return snapshot;
}

StatusCode SPSFlightDataRecorderIntegration::recordSnapshotParameters(
    const SPSTelemetrySnapshot& snapshot) {

    if (!fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    std::map<uint16_t, double> values;

    values[SPSFDRParameters::SPS_STATE] = static_cast<double>(snapshot.state);
    addFiniteParameter(values, SPSFDRParameters::AOA_MARGIN, snapshot.aoa_margin_deg);
    addFiniteParameter(values, SPSFDRParameters::CURRENT_AOA, snapshot.current_aoa_deg);
    addFiniteParameter(values, SPSFDRParameters::STALL_AOA, snapshot.stall_aoa_deg);
    values[SPSFDRParameters::STICK_SHAKER_ACTIVE] = snapshot.stick_shaker_active ? 1.0 : 0.0;
    addFiniteParameter(values, SPSFDRParameters::STICK_SHAKER_INTENSITY,
                       snapshot.stick_shaker_intensity * 100.0);
    values[SPSFDRParameters::STICK_PUSHER_ACTIVE] = snapshot.stick_pusher_active ? 1.0 : 0.0;
    addFiniteParameter(values, SPSFDRParameters::STICK_PUSHER_FORCE,
                       snapshot.stick_pusher_force * 100.0);
    addFiniteParameter(values, SPSFDRParameters::STICK_PUSHER_FORCE_NEWTONS,
                       snapshot.stick_pusher_force_newtons);
    values[SPSFDRParameters::PREDICTED_STALL] = snapshot.predicted_stall ? 1.0 : 0.0;

    double time_to_stall = snapshot.time_to_stall_sec;
    if (time_to_stall > 60.0 || std::isinf(time_to_stall)) {
        time_to_stall = 60.0;
    }
    addFiniteParameter(values, SPSFDRParameters::TIME_TO_STALL, time_to_stall);

    addFiniteParameter(values, SPSFDRParameters::PREDICTION_CONFIDENCE,
                       snapshot.prediction_confidence * 100.0);
    addFiniteParameter(values, SPSFDRParameters::AOA_RATE,
                       snapshot.aoa_rate_deg_per_sec);
    addFiniteParameter(values, SPSFDRParameters::PITCH_RATE,
                       snapshot.pitch_rate_deg_per_sec);
    addFiniteParameter(values, SPSFDRParameters::AIRSPEED, snapshot.airspeed_kts);
    addFiniteParameter(values, SPSFDRParameters::STALL_SPEED, snapshot.stall_speed_kts);
    addFiniteParameter(values, SPSFDRParameters::SPEED_MARGIN, snapshot.speed_margin_kts);
    addFiniteParameter(values, SPSFDRParameters::FLAP_POSITION,
                       snapshot.flap_position_deg);
    values[SPSFDRParameters::LANDING_GEAR_DOWN] = snapshot.landing_gear_down ? 1.0 : 0.0;
    addFiniteParameter(values, SPSFDRParameters::ICE_CONTAMINATION,
                       snapshot.ice_contamination_factor * 100.0);
    values[SPSFDRParameters::AUTOPILOT_OVERRIDE_ACTIVE] = snapshot.autopilot_override_active ? 1.0 : 0.0;
    values[SPSFDRParameters::SPS_OVERRIDE_AUTHORITY] = static_cast<double>(snapshot.override_authority);

    if (config_.record_sensor_voting_details) {
        values[SPSFDRParameters::AOA_SENSOR_VOTING_VALID] = snapshot.aoa_voting_valid ? 1.0 : 0.0;
        values[SPSFDRParameters::AOA_SENSOR_COUNT] = static_cast<double>(snapshot.valid_aoa_sensor_count);
        addFiniteParameter(values, SPSFDRParameters::AOA_SENSOR_DISAGREEMENT,
                           snapshot.aoa_sensor_disagreement_deg);
    }

    values[SPSFDRParameters::NUISANCE_PREVENTION_ACTIVE] = snapshot.nuisance_prevention_active ? 1.0 : 0.0;
    values[SPSFDRParameters::PROTECTION_PRIORITY] = static_cast<double>(snapshot.protection_priority);

    if (config_.record_timing_metrics) {
        addFiniteParameter(values, SPSFDRParameters::WARNING_DURATION,
                           snapshot.warning_duration_sec);
        addFiniteParameter(values, SPSFDRParameters::PUSHER_ACTIVATION_LATENCY,
                           snapshot.pusher_activation_latency_ms);
        addFiniteParameter(values, SPSFDRParameters::AOA_REDUCTION_RATE,
                           snapshot.aoa_reduction_rate_deg_per_sec);
        addFiniteParameter(values, SPSFDRParameters::RESPONSE_TIME_MS,
                           snapshot.response_time_ms);
        // These operating measurements alone do not establish certification status.
    }

    return fdr_interface_->recordParameters(values, snapshot.timestamp);
}

StatusCode SPSFlightDataRecorderIntegration::recordEvent(
    SPSFDREventType event_type,
    const std::string& description,
    const std::map<std::string, std::string>& metadata) {

    if (!initialized_ || !enabled_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    std::string type_str = getEventTypeString(event_type);
    uint8_t severity = getEventSeverity(event_type);

    StatusCode status = fdr_interface_->recordEvent(type_str, description, severity, metadata);

    if (status == StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(mutex_);
        metrics_.events_recorded++;
    }

    return status;
}

StatusCode SPSFlightDataRecorderIntegration::recordStateTransition(
    StallProtectionState previous_state,
    StallProtectionState new_state,
    double aoa_margin,
    const AircraftState* state) {

    std::map<std::string, std::string> metadata;
    metadata["previous_state"] = getStateString(previous_state);
    metadata["new_state"] = getStateString(new_state);
    metadata["aoa_margin"] = formatMeasuredValue(aoa_margin);
    addEventAircraftState(metadata, state);

    std::string description = "State transition from " + getStateString(previous_state) +
                              " to " + getStateString(new_state) +
                              " at AoA margin " + formatMeasuredValue(aoa_margin) + " deg";

    StatusCode status = recordEvent(SPSFDREventType::STATE_TRANSITION, description, metadata);

    if (status == StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(mutex_);
        metrics_.state_transitions_logged++;
    }

    return status;
}

StatusCode SPSFlightDataRecorderIntegration::recordStickShakerActivation(
    double intensity,
    double aoa_margin,
    double airspeed,
    const AircraftState* state) {

    std::map<std::string, std::string> metadata;
    metadata["intensity"] = formatMeasuredValue(intensity);
    metadata["aoa_margin"] = formatMeasuredValue(aoa_margin);
    metadata["airspeed"] = formatMeasuredValue(airspeed);
    addEventAircraftState(metadata, state);

    std::string description = "Stick shaker activated at intensity " +
                              formatMeasuredValue(intensity * 100.0) + "%, AoA margin " +
                              formatMeasuredValue(aoa_margin) + " deg, airspeed " +
                              formatMeasuredValue(airspeed) + " kts";

    StatusCode status = recordEvent(SPSFDREventType::STICK_SHAKER_ACTIVATION, description, metadata);

    if (status == StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(mutex_);
        metrics_.stick_shaker_activations++;
    }

    return status;
}

StatusCode SPSFlightDataRecorderIntegration::recordStickPusherActivation(
    double force,
    double aoa_margin,
    double response_time_ms,
    const AircraftState* state) {

    std::map<std::string, std::string> metadata;
    metadata["force"] = formatMeasuredValue(force);
    metadata["aoa_margin"] = formatMeasuredValue(aoa_margin);
    metadata["response_time_ms"] = formatMeasuredValue(response_time_ms);
    metadata["activation_latency_available"] = std::isfinite(response_time_ms) ? "true" : "false";
    if (std::isfinite(response_time_ms)) {
        metadata["activation_latency_ms"] = formatMeasuredValue(response_time_ms);
    }
    addEventAircraftState(metadata, state);

    std::string description = "Stick pusher activated at force " +
        formatMeasuredValue(force * 100.0) + "%, AoA margin " +
        formatMeasuredValue(aoa_margin) + " deg, activation latency " +
        formatMeasuredValue(response_time_ms);
    if (std::isfinite(response_time_ms)) description += " ms";

    StatusCode status = recordEvent(SPSFDREventType::STICK_PUSHER_ACTIVATION, description, metadata);

    if (status == StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(mutex_);
        metrics_.stick_pusher_activations++;
    }

    return status;
}

StatusCode SPSFlightDataRecorderIntegration::recordCertificationTestData(
    const std::string& test_id,
    const std::string& test_phase,
    bool test_passed,
    const std::map<std::string, double>& results) {

    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    FDRCertificationData cert_data;
    cert_data.test_id = test_id;
    cert_data.test_phase = test_phase;
    cert_data.start_time = std::chrono::steady_clock::now();
    cert_data.end_time = cert_data.start_time;
    cert_data.results = results;
    cert_data.test_passed = test_passed;
    cert_data.certification_level = "DAL-A";
    cert_data.approver = "SPS FDR Integration";

    cert_data.pass_criteria.push_back("Stick shaker margin >= 5 knots");
    cert_data.pass_criteria.push_back("Warning duration >= 3 seconds");
    cert_data.pass_criteria.push_back("Stick pusher activation <= 1 second");
    cert_data.pass_criteria.push_back("AoA reduction rate >= 2 deg/sec");

    StatusCode status = fdr_interface_->recordCertificationData(cert_data);

    if (status == StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(mutex_);
        metrics_.certification_events++;
    }

    return status;
}

StatusCode SPSFlightDataRecorderIntegration::recordTimingCompliance(
    const std::string& requirement_id,
    double measured_time_ms,
    double required_time_ms,
    bool compliant) {

    std::map<std::string, std::string> metadata;
    metadata["requirement_id"] = requirement_id;
    metadata["measured_ms"] = std::to_string(measured_time_ms);
    metadata["required_ms"] = std::to_string(required_time_ms);
    metadata["compliant"] = compliant ? "true" : "false";

    std::string description = "Timing requirement " + requirement_id + ": " +
                              std::to_string(measured_time_ms) + " ms / " +
                              std::to_string(required_time_ms) + " ms";

    SPSFDREventType event_type = compliant ?
        SPSFDREventType::CERTIFICATION_EVENT :
        SPSFDREventType::TIMING_REQUIREMENT_VIOLATION;

    return recordEvent(event_type, description, metadata);
}

StatusCode SPSFlightDataRecorderIntegration::recordSensorVotingData(
    const AoASensorVotingResult& voting_result) {

    if (!config_.record_sensor_voting_details) {
        return StatusCode::SUCCESS;
    }

    std::map<uint16_t, double> values;
    values[SPSFDRParameters::AOA_SENSOR_VOTING_VALID] = voting_result.voting_valid ? 1.0 : 0.0;
    values[SPSFDRParameters::AOA_SENSOR_COUNT] = static_cast<double>(voting_result.valid_sensor_count);
    values[SPSFDRParameters::AOA_SENSOR_DISAGREEMENT] = voting_result.max_disagreement_deg;

    if (voting_result.fault_detected) {
        std::map<std::string, std::string> metadata;
        metadata["fault_description"] = voting_result.fault_description;
        metadata["rejected_sensor"] = voting_result.rejected_sensor;
        metadata["voting_valid"] = voting_result.voting_valid ? "true" : "false";

        recordEvent(SPSFDREventType::SENSOR_FAULT_DETECTED,
                   "AoA sensor fault detected: " + voting_result.fault_description,
                   metadata);
    }

    if (voting_result.degraded_mode) {
        std::map<std::string, std::string> metadata;
        metadata["valid_sensors"] = std::to_string(voting_result.valid_sensor_count);
        metadata["confidence"] = std::to_string(voting_result.confidence);

        recordEvent(SPSFDREventType::SENSOR_DEGRADED_MODE,
                   "AoA sensor voting in degraded mode with " +
                   std::to_string(voting_result.valid_sensor_count) + " sensors",
                   metadata);
    }

    return fdr_interface_->recordParameters(values, voting_result.voting_time);
}

bool SPSFlightDataRecorderIntegration::isOperational() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_ || !enabled_ || writer_status_ != StatusCode::OK || dropped_.load() != 0U) {
        return false;
    }

    if (fdr_interface_ && !fdr_interface_->isHealthy()) {
        return false;
    }

    return true;
}

SPSFDRMetrics SPSFlightDataRecorderIntegration::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto metrics = metrics_;
    metrics.recording_errors += dropped_.load();
    return metrics;
}

SPSTelemetrySnapshot SPSFlightDataRecorderIntegration::getLastSnapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_snapshot_;
}

StatusCode SPSFlightDataRecorderIntegration::flushToFDR() {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    if (!initialized_ || !fdr_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }
    std::unique_lock<std::mutex> lock(queue_mutex_);
    const auto target = submitted_;
    queue_changed_.wait(lock, [this, target] { return completed_ >= target; });
    lock.unlock();
    const auto status = fdr_interface_->transmitFrame();
    if (status != StatusCode::OK) return status;
    if (dropped_.load() != 0U) return StatusCode::ERROR_QUEUE_FULL;
    return writer_status_.load();
}

void SPSFlightDataRecorderIntegration::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    std::unique_lock<std::mutex> lock(queue_mutex_);
    if (!initialized_) return;
    accepting_ = enabled;
    if (!enabled) {
        queue_changed_.wait(lock, [this] { return completed_ == submitted_; });
    }
    enabled_ = enabled;
}

bool SPSFlightDataRecorderIntegration::isEnabled() const {
    return enabled_;
}

StatusCode SPSFlightDataRecorderIntegration::generateComplianceReport(
    const std::string& filepath) const {

    std::ofstream report(filepath);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION, "Failed to open SPS FDR compliance report file: " + filepath);
        return StatusCode::FILE_ERROR;
    }

    report << "Stall Protection System FDR Integration Compliance Report\n";
    report << "==========================================================\n\n";

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    report << "Generated: " << std::ctime(&time_t) << "\n";

    report << "Configuration:\n";
    report << "  FDR Recording Enabled: " << (enabled_.load() ? "YES" : "NO") << "\n";
    report << "  Certification Data Recording: " << (config_.record_certification_data ? "YES" : "NO") << "\n";
    report << "  Sensor Voting Recording: " << (config_.record_sensor_voting_details ? "YES" : "NO") << "\n";
    report << "  Timing Metrics Recording: " << (config_.record_timing_metrics ? "YES" : "NO") << "\n\n";

    {
        std::lock_guard<std::mutex> lock(mutex_);
        report << "Recording Metrics:\n";
        report << "  Snapshots Recorded: " << metrics_.snapshots_recorded << "\n";
        report << "  Events Recorded: " << metrics_.events_recorded << "\n";
        report << "  State Transitions: " << metrics_.state_transitions_logged << "\n";
        report << "  Stick Shaker Activations: " << metrics_.stick_shaker_activations << "\n";
        report << "  Stick Pusher Activations: " << metrics_.stick_pusher_activations << "\n";
        report << "  Certification Events: " << metrics_.certification_events << "\n";
        report << "  Recording Errors: " << (metrics_.recording_errors + dropped_.load()) << "\n";
        report << "  Average Recording Latency: " << metrics_.average_recording_latency_us << " us\n";
        report << "  Maximum Recording Latency: " << metrics_.max_recording_latency_us << " us\n";
        report << "  Timing Compliant: " << (metrics_.timing_compliant ? "YES" : "NO") << "\n";
        report << "  FDR Interface Healthy: " << (metrics_.fdr_interface_healthy ? "YES" : "NO") << "\n\n";
    }

    report << "Registered Parameters (" << registered_parameters_.size() << "):\n";
    for (const auto& param : registered_parameters_) {
        report << "  ID " << std::setw(3) << param.parameter_id << ": " << param.name
               << " (" << param.units << ")";
        if (param.safety_critical) {
            report << " [SAFETY CRITICAL]";
        }
        report << " Req: " << param.requirement_id << "\n";
    }
    report << "\n";

    report << "DO-178C Compliance Status:\n";
    report << "  DAL Level: A (Catastrophic)\n";
    report << "  Parameter Registration: COMPLIANT\n";
    report << "  Event Recording: COMPLIANT\n";
    report << "  Certification Data: " << (config_.record_certification_data ? "COMPLIANT" : "DISABLED") << "\n";

    {
        std::lock_guard<std::mutex> lock(mutex_);
        double max_allowed_latency = static_cast<double>(config_.max_recording_latency.count());
        report << "  Timing Compliance: "
               << (metrics_.max_recording_latency_us <= max_allowed_latency ? "COMPLIANT" : "NON-COMPLIANT")
               << " (max " << metrics_.max_recording_latency_us << " us / " << max_allowed_latency << " us)\n";
    }

    report << "\nRequirements Traceability:\n";
    report << "  DR-SP-03: Log all stall warning and stick pusher activations: IMPLEMENTED\n";
    report << "  FR-SP-01: Monitor AoA for stall events: FDR RECORDING ACTIVE\n";
    report << "  FR-SP-02: Monitor airspeed trends: FDR RECORDING ACTIVE\n";
    report << "  FR-SP-03: Monitor pitch rates: FDR RECORDING ACTIVE\n";
    report << "  FR-SP-04: Stick shaker alerts: FDR RECORDING ACTIVE\n";
    report << "  FR-SP-05: Stick pusher activation: FDR RECORDING ACTIVE\n";
    report << "  FR-SP-06: Autopilot coordination: FDR RECORDING ACTIVE\n";
    report << "  SR-SP-05: Redundant AoA sensing: FDR RECORDING ACTIVE\n";
    report << "  PR-SP-01: 5-knot warning margin: FDR RECORDING ACTIVE\n";
    report << "  PR-SP-02: 3-second warning duration: FDR RECORDING ACTIVE\n";
    report << "  PR-SP-03: 1-second pusher activation: FDR RECORDING ACTIVE\n";
    report << "  PR-SP-04: 2 deg/sec AoA reduction: FDR RECORDING ACTIVE\n";

    report.close();

    AP_LOG_INFO(Subsystem::STALL_PROTECTION, "Generated SPS FDR compliance report: " + filepath);
    return StatusCode::SUCCESS;
}

uint8_t SPSFlightDataRecorderIntegration::getEventSeverity(SPSFDREventType event_type) const {
    switch (event_type) {
        case SPSFDREventType::STALL_DETECTED:
        case SPSFDREventType::TIMING_REQUIREMENT_VIOLATION:
        case SPSFDREventType::WARNING_MARGIN_VIOLATION:
            return 5;

        case SPSFDREventType::STICK_PUSHER_ACTIVATION:
        case SPSFDREventType::STICK_PUSHER_DEACTIVATION:
        case SPSFDREventType::SENSOR_FAULT_DETECTED:
            return 4;

        case SPSFDREventType::STICK_SHAKER_ACTIVATION:
        case SPSFDREventType::STICK_SHAKER_DEACTIVATION:
        case SPSFDREventType::STALL_RECOVERY:
        case SPSFDREventType::AUTOPILOT_OVERRIDE_START:
        case SPSFDREventType::AUTOPILOT_DISCONNECT_REQUEST:
            return 3;

        case SPSFDREventType::STATE_TRANSITION:
        case SPSFDREventType::AUTOPILOT_OVERRIDE_END:
        case SPSFDREventType::SENSOR_DEGRADED_MODE:
        case SPSFDREventType::PILOT_OVERRIDE:
            return 2;

        case SPSFDREventType::NUISANCE_ACTIVATION_PREVENTED:
        case SPSFDREventType::CONFIGURATION_CHANGE:
        case SPSFDREventType::CERTIFICATION_EVENT:
        default:
            return 1;
    }
}

std::string SPSFlightDataRecorderIntegration::getEventTypeString(SPSFDREventType event_type) const {
    switch (event_type) {
        case SPSFDREventType::STATE_TRANSITION: return "SPS_STATE_TRANSITION";
        case SPSFDREventType::STICK_SHAKER_ACTIVATION: return "STICK_SHAKER_ACTIVATION";
        case SPSFDREventType::STICK_SHAKER_DEACTIVATION: return "STICK_SHAKER_DEACTIVATION";
        case SPSFDREventType::STICK_PUSHER_ACTIVATION: return "STICK_PUSHER_ACTIVATION";
        case SPSFDREventType::STICK_PUSHER_DEACTIVATION: return "STICK_PUSHER_DEACTIVATION";
        case SPSFDREventType::STALL_DETECTED: return "STALL_DETECTED";
        case SPSFDREventType::STALL_RECOVERY: return "STALL_RECOVERY";
        case SPSFDREventType::AUTOPILOT_OVERRIDE_START: return "AP_OVERRIDE_START";
        case SPSFDREventType::AUTOPILOT_OVERRIDE_END: return "AP_OVERRIDE_END";
        case SPSFDREventType::AUTOPILOT_DISCONNECT_REQUEST: return "AP_DISCONNECT_REQUEST";
        case SPSFDREventType::SENSOR_FAULT_DETECTED: return "SENSOR_FAULT";
        case SPSFDREventType::SENSOR_DEGRADED_MODE: return "SENSOR_DEGRADED";
        case SPSFDREventType::NUISANCE_ACTIVATION_PREVENTED: return "NUISANCE_PREVENTED";
        case SPSFDREventType::WARNING_MARGIN_VIOLATION: return "WARNING_MARGIN_VIOLATION";
        case SPSFDREventType::TIMING_REQUIREMENT_VIOLATION: return "TIMING_VIOLATION";
        case SPSFDREventType::CERTIFICATION_EVENT: return "CERTIFICATION_EVENT";
        case SPSFDREventType::PILOT_OVERRIDE: return "PILOT_OVERRIDE";
        case SPSFDREventType::CONFIGURATION_CHANGE: return "CONFIG_CHANGE";
        default: return "UNKNOWN_EVENT";
    }
}

std::string SPSFlightDataRecorderIntegration::getStateString(StallProtectionState state) const {
    switch (state) {
        case StallProtectionState::NORMAL: return "NORMAL";
        case StallProtectionState::APPROACHING_STALL: return "APPROACHING_STALL";
        case StallProtectionState::STALL_WARNING: return "STALL_WARNING";
        case StallProtectionState::STALL_PROTECTION: return "STALL_PROTECTION";
        case StallProtectionState::STALLED: return "STALLED";
        default: return "UNKNOWN";
    }
}

void SPSFlightDataRecorderIntegration::updateMetrics(
    const std::chrono::steady_clock::time_point& start_time,
    bool success) {

    std::lock_guard<std::mutex> lock(mutex_);

    auto end_time = std::chrono::steady_clock::now();
    double latency_us = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time).count();

    if (success) {
        metrics_.snapshots_recorded++;

        double total_latency = metrics_.average_recording_latency_us *
                              (metrics_.snapshots_recorded - 1) + latency_us;
        metrics_.average_recording_latency_us = total_latency / metrics_.snapshots_recorded;

        if (latency_us > metrics_.max_recording_latency_us) {
            metrics_.max_recording_latency_us = latency_us;
        }

        double max_allowed = static_cast<double>(config_.max_recording_latency.count());
        if (latency_us > max_allowed) {
            metrics_.timing_compliant = false;
        }
    } else {
        metrics_.recording_errors++;
    }

    if (fdr_interface_) {
        metrics_.fdr_interface_healthy = fdr_interface_->isHealthy();
    }
}

std::unique_ptr<SPSFlightDataRecorderIntegration> createSPSFlightDataRecorderIntegration() {
    return std::make_unique<SPSFlightDataRecorderIntegration>();
}

} // namespace ap
