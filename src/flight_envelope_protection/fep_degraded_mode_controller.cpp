#include "fep_degraded_mode_controller.h"
#include "aircraft_state_publisher.h"
#include "sensor_sample_validation.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ap {

namespace {

constexpr double MIN_COMPUTED_AOA_AIRSPEED_KTS = 20.0;
constexpr double MIN_VALID_COMPUTED_AOA_DEG = -20.0;
constexpr double MAX_VALID_COMPUTED_AOA_DEG = 40.0;
constexpr double MIN_VALID_AIRSPEED_KTS = 0.0;
constexpr double MAX_VALID_AIRSPEED_KTS = 600.0;
constexpr double KNOTS_TO_METERS_PER_SECOND = 0.514444;
constexpr double FEET_PER_MINUTE_TO_METERS_PER_SECOND = 0.00508;
constexpr double RADIANS_TO_DEGREES = 180.0 / M_PI;

bool isValidComputedAoA(double value) {
    return std::isfinite(value) &&
           value >= MIN_VALID_COMPUTED_AOA_DEG &&
           value <= MAX_VALID_COMPUTED_AOA_DEG;
}

bool isValidAirspeed(double value) {
    return std::isfinite(value) &&
           value >= MIN_VALID_AIRSPEED_KTS &&
           value <= MAX_VALID_AIRSPEED_KTS;
}

bool hasAoaChannelReading(double value, bool reading_available) {
    return reading_available || (!std::isnan(value) && value != 0.0);
}

bool deriveAoAFromAircraftState(const AircraftState& state, double& value) {
    const double airspeed_kts = state.airspeed;
    const double pitch_deg = state.attitude.pitch;
    const double vertical_speed_fpm = state.vertical_speed;

    if (!std::isfinite(airspeed_kts) ||
        airspeed_kts < MIN_COMPUTED_AOA_AIRSPEED_KTS ||
        !std::isfinite(pitch_deg) ||
        !std::isfinite(vertical_speed_fpm)) {
        return false;
    }

    const double airspeed_mps = airspeed_kts * KNOTS_TO_METERS_PER_SECOND;
    const double vertical_speed_mps =
        vertical_speed_fpm * FEET_PER_MINUTE_TO_METERS_PER_SECOND;
    const double flight_path_angle_deg =
        std::atan2(vertical_speed_mps, airspeed_mps) * RADIANS_TO_DEGREES;
    value = pitch_deg - flight_path_angle_deg;
    return isValidComputedAoA(value);
}

TimePoint stateMeasurementTime(const AircraftState& state, TimePoint now) {
    return state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE
        ? state.oldest_contributing_sample : now;
}

bool isFreshIndependentProbe(const AircraftState& state,
                             TimePoint measurement_time,
                             TimePoint now,
                             std::chrono::milliseconds maximum_age) {
    return state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
           isSensorSampleFresh(measurement_time, now, maximum_age);
}

double acceptedEstimateQuality(const AircraftState& state) {
    if (!std::isfinite(state.system_health) ||
        !std::isfinite(state.sensor_degradation)) {
        return 0.0;
    }
    return std::clamp(state.system_health, 0.0, 1.0) *
           (1.0 - std::clamp(state.sensor_degradation, 0.0, 1.0));
}

}

// ============================================================================
// Helper Functions
// ============================================================================

std::string sensorTypeToString(FEPSensorType type) {
    switch (type) {
        case FEPSensorType::AIRSPEED_PRIMARY: return "Airspeed Primary";
        case FEPSensorType::AIRSPEED_SECONDARY: return "Airspeed Secondary";
        case FEPSensorType::AIRSPEED_STANDBY: return "Airspeed Standby";
        case FEPSensorType::AOA_PRIMARY: return "AOA Primary";
        case FEPSensorType::AOA_SECONDARY: return "AOA Secondary";
        case FEPSensorType::AOA_TERTIARY: return "AOA Tertiary";
        case FEPSensorType::AOA_COMPUTED: return "AOA Computed";
        case FEPSensorType::BANK_ANGLE_PRIMARY: return "Bank Angle Primary";
        case FEPSensorType::BANK_ANGLE_SECONDARY: return "Bank Angle Secondary";
        case FEPSensorType::PITCH_ANGLE_PRIMARY: return "Pitch Angle Primary";
        case FEPSensorType::PITCH_ANGLE_SECONDARY: return "Pitch Angle Secondary";
        case FEPSensorType::LOAD_FACTOR_PRIMARY: return "Load Factor Primary";
        case FEPSensorType::LOAD_FACTOR_SECONDARY: return "Load Factor Secondary";
        case FEPSensorType::FUSED_STATE_ESTIMATE: return "Fused State Estimate";
        default: return "Unknown";
    }
}

std::string severityToString(DegradedModeSeverity severity) {
    switch (severity) {
        case DegradedModeSeverity::NORMAL: return "NORMAL";
        case DegradedModeSeverity::MINOR: return "MINOR";
        case DegradedModeSeverity::MODERATE: return "MODERATE";
        case DegradedModeSeverity::SEVERE: return "SEVERE";
        case DegradedModeSeverity::CRITICAL: return "CRITICAL";
        default: return "UNKNOWN";
    }
}

// ============================================================================
// FEPDegradedModeController Implementation
// ============================================================================

FEPDegradedModeController::FEPDegradedModeController(
    const AircraftConfiguration& config,
    const FEPDegradedModeConfig& degraded_config)
    : aircraft_config_(config),
      degraded_config_(degraded_config),
      protection_available_(true),
      previous_protection_available_(true) {

    // Initialize sensor health for all sensor types
    auto initSensor = [this](FEPSensorType type, bool is_primary) {
        FEPSensorHealth health;
        health.sensor_type = type;
        health.is_valid = true;
        health.is_primary = is_primary;
        health.is_in_use = is_primary;
        health.confidence = 1.0;
        health.last_valid_time = std::chrono::steady_clock::now();
        sensor_health_[type] = health;
    };

    // Airspeed sensors
    initSensor(FEPSensorType::AIRSPEED_PRIMARY, true);
    initSensor(FEPSensorType::AIRSPEED_SECONDARY, false);
    initSensor(FEPSensorType::AIRSPEED_STANDBY, false);

    // AOA sensors
    initSensor(FEPSensorType::AOA_PRIMARY, true);
    initSensor(FEPSensorType::AOA_SECONDARY, false);
    initSensor(FEPSensorType::AOA_TERTIARY, false);
    initSensor(FEPSensorType::AOA_COMPUTED, false);

    // Attitude sensors
    initSensor(FEPSensorType::BANK_ANGLE_PRIMARY, true);
    initSensor(FEPSensorType::BANK_ANGLE_SECONDARY, false);
    initSensor(FEPSensorType::PITCH_ANGLE_PRIMARY, true);
    initSensor(FEPSensorType::PITCH_ANGLE_SECONDARY, false);

    // Load factor sensors
    initSensor(FEPSensorType::LOAD_FACTOR_PRIMARY, true);
    initSensor(FEPSensorType::LOAD_FACTOR_SECONDARY, false);

    // Initialize degraded state
    degraded_state_.severity = DegradedModeSeverity::NORMAL;
    degraded_state_.is_degraded = false;
    degraded_state_.protection_available = true;

    // Initialize timing
    last_update_time_ = std::chrono::steady_clock::now();
    last_switchover_time_ = std::chrono::steady_clock::now();
}

StatusCode FEPDegradedModeController::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Run self-test to verify initial sensor configuration
    StatusCode test_result = runSelfTest();
    if (test_result != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "FEP Degraded Mode Controller self-test failed");
        return test_result;
    }

    // Reset statistics
    {
        std::lock_guard<std::mutex> stats_lock(stats_mutex_);
        statistics_ = FEPDegradedModeStatistics();
    }

    // Reset state
    degraded_state_.severity = DegradedModeSeverity::NORMAL;
    degraded_state_.is_degraded = false;
    degraded_state_.protection_available = true;
    protection_available_ = true;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "FEP Degraded Mode Controller initialized (SR-FEP-06 compliance)");

    return StatusCode::OK;
}

StatusCode FEPDegradedModeController::updateSensorStatus(const AircraftState& state) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto update_start = std::chrono::steady_clock::now();
    last_state_ = state;
    has_last_state_ = true;

    // Store previous state for change detection
    previous_state_ = degraded_state_;
    previous_protection_available_ = protection_available_;

    // Update sensor health from SensorStatus in AircraftState
    updateAirspeedSensorHealth(state);
    selectBestAirspeedSource();

    // The computed AoA fallback must use the selected airspeed source. The
    // top level airspeed field may still contain the failed primary reading.
    const auto& selected_airspeed =
        sensor_health_[degraded_state_.active_airspeed_source];
    if (state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE &&
        selected_airspeed.is_valid && isValidAirspeed(selected_airspeed.current_value)) {
        AircraftState aoa_input_state = state;
        aoa_input_state.airspeed = selected_airspeed.current_value;
        updateAOASensorHealth(aoa_input_state);
    } else {
        updateAOASensorHealth(state);
    }
    updateAttitudeSensorHealth(state);

    // Select best available sources for each parameter
    selectBestAOASource();
    selectBestBankAngleSource();

    degraded_state_.airspeed_degraded = degraded_state_.airspeed_degraded ||
                                        state.sensor_status.airspeed_degraded;
    degraded_state_.aoa_degraded = degraded_state_.aoa_degraded ||
                                   state.sensor_status.aoa_degraded;

    // Update fused sensor values with best available data
    updateFusedSensorValues(state);

    // Update degraded mode state
    updateDegradedModeState();

    // Check protection availability
    protection_available_ = degraded_state_.protection_available;

    // Check timing compliance
    auto update_end = std::chrono::steady_clock::now();
    auto update_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        update_end - update_start);

    if (update_duration > degraded_config_.max_degraded_detection_time) {
        timing_violations_++;
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "Degraded mode detection timing violation: "
                      + std::to_string(update_duration.count()) + " ms > "
                      + std::to_string(degraded_config_.max_degraded_detection_time.count()) + " ms");
    }

    last_update_time_ = update_end;

    // Update statistics
    updateStatistics();

    // Invoke callbacks if state changed
    invokeCallbacks();

    return StatusCode::OK;
}

void FEPDegradedModeController::updateAirspeedSensorHealth(const AircraftState& state) {
    const auto& sensor_status = state.sensor_status;
    auto now = std::chrono::steady_clock::now();
    const auto measurement_time = stateMeasurementTime(state, now);
    const bool measurement_fresh = isFreshIndependentProbe(
        state, measurement_time, now, degraded_config_.max_sensor_age);

    const double primary_value = std::isnan(sensor_status.airspeed_primary_kts) &&
        state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE
        ? state.airspeed : sensor_status.airspeed_primary_kts;
    const double secondary_value = sensor_status.airspeed_secondary_kts;
    const double standby_value = sensor_status.airspeed_standby_kts;

    // Primary airspeed sensor
    auto& primary = sensor_health_[FEPSensorType::AIRSPEED_PRIMARY];
    const double primary_confidence = sensor_status.independent_quality_available
        ? sensor_status.airspeed_primary_quality
        : (sensor_status.airspeed_degraded ? 0.4 : 1.0);
    const double secondary_confidence = sensor_status.independent_quality_available
        ? sensor_status.airspeed_secondary_quality : 0.95;
    if (measurement_fresh && sensor_status.any_airspeed_valid &&
        sensor_status.airspeed_primary_valid && isValidAirspeed(primary_value) &&
        primary_confidence <= 1.0 && primary_confidence >= degraded_config_.min_confidence_threshold) {
        primary.is_valid = true;
        primary.current_value = primary_value;
        primary.last_valid_value = primary_value;
        primary.last_valid_time = measurement_time;
        primary.confidence = primary_confidence;
        primary.consecutive_failures = 0;
    } else {
        if (primary.is_valid) {
            markSensorFailed(FEPSensorType::AIRSPEED_PRIMARY,
                             "Primary airspeed sensor invalid or below confidence threshold");
        }
        primary.is_valid = false;
        primary.confidence = 0.0;
        primary.consecutive_failures++;
    }

    // Secondary airspeed sensor
    auto& secondary = sensor_health_[FEPSensorType::AIRSPEED_SECONDARY];
    if (sensor_status.airspeed_secondary_valid && std::isnan(secondary_value)) {
        secondary.is_valid = false;
        secondary.confidence = 0.0;
        secondary.consecutive_failures = 0;
    } else if (measurement_fresh && sensor_status.any_airspeed_valid &&
        sensor_status.airspeed_secondary_valid && isValidAirspeed(secondary_value) &&
        secondary_confidence <= 1.0 && secondary_confidence >= degraded_config_.min_confidence_threshold) {
        secondary.is_valid = true;
        secondary.current_value = secondary_value;
        secondary.last_valid_value = secondary_value;
        secondary.last_valid_time = measurement_time;
        secondary.confidence = secondary_confidence;
        secondary.consecutive_failures = 0;
    } else {
        if (secondary.is_valid) {
            markSensorFailed(FEPSensorType::AIRSPEED_SECONDARY,
                             "Secondary airspeed sensor invalid or unavailable");
        }
        secondary.is_valid = false;
        secondary.confidence = 0.0;
        secondary.consecutive_failures++;
    }

    // Standby airspeed sensor
    auto& standby = sensor_health_[FEPSensorType::AIRSPEED_STANDBY];
    if (!sensor_status.airspeed_standby_installed ||
        (sensor_status.airspeed_standby_valid && std::isnan(standby_value))) {
        standby.is_valid = false;
        standby.confidence = 0.0;
        standby.consecutive_failures = 0;
    } else if (measurement_fresh && sensor_status.any_airspeed_valid &&
        sensor_status.airspeed_standby_valid && isValidAirspeed(standby_value) &&
        0.85 >= degraded_config_.min_confidence_threshold) {
        standby.is_valid = true;
        standby.current_value = standby_value;
        standby.last_valid_value = standby_value;
        standby.last_valid_time = measurement_time;
        standby.confidence = 0.85;  // Lower confidence for standby
        standby.consecutive_failures = 0;
    } else {
        if (standby.is_valid) {
            markSensorFailed(FEPSensorType::AIRSPEED_STANDBY,
                             "Standby airspeed sensor invalid or unavailable");
        }
        standby.is_valid = false;
        standby.confidence = 0.0;
        standby.consecutive_failures++;
    }
}

void FEPDegradedModeController::updateAOASensorHealth(const AircraftState& state) {
    const auto& sensor_status = state.sensor_status;
    auto now = std::chrono::steady_clock::now();

    const bool primary_reading_available = hasAoaChannelReading(
        sensor_status.aoa_primary_deg, sensor_status.aoa_primary_reading_available);
    const bool secondary_reading_available = hasAoaChannelReading(
        sensor_status.aoa_secondary_deg, sensor_status.aoa_secondary_reading_available);
    const bool tertiary_reading_available = hasAoaChannelReading(
        sensor_status.aoa_tertiary_deg, sensor_status.aoa_tertiary_reading_available);
    const double primary_value = primary_reading_available
        ? sensor_status.aoa_primary_deg
        : state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE
            ? std::numeric_limits<double>::quiet_NaN() : state.angle_of_attack;
    const double secondary_value = secondary_reading_available
        ? sensor_status.aoa_secondary_deg
        : std::numeric_limits<double>::quiet_NaN();
    const double tertiary_value = tertiary_reading_available
        ? sensor_status.aoa_tertiary_deg
        : std::numeric_limits<double>::quiet_NaN();
    const auto sample_time = stateMeasurementTime(state, now);
    const auto channel_time = [&](TimePoint timestamp, bool reading_available) {
        return state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
               reading_available && timestamp != TimePoint{} ? timestamp : sample_time;
    };
    const auto primary_time = channel_time(
        sensor_status.aoa_primary_timestamp, primary_reading_available);
    const auto secondary_time = channel_time(
        sensor_status.aoa_secondary_timestamp, secondary_reading_available);
    const auto tertiary_time = channel_time(
        sensor_status.aoa_tertiary_timestamp, tertiary_reading_available);
    const bool any_aoa_available = sensor_status.any_aoa_valid &&
                                   !sensor_status.all_aoa_invalid;

    // Primary AOA sensor
    auto& primary = sensor_health_[FEPSensorType::AOA_PRIMARY];
    const double primary_confidence = sensor_status.independent_quality_available
        ? sensor_status.aoa_primary_quality
        : (sensor_status.aoa_degraded ? 0.4 : 1.0);
    const double secondary_confidence = sensor_status.independent_quality_available
        ? sensor_status.aoa_secondary_quality : 0.95;
    if (any_aoa_available && isFreshIndependentProbe(
            state, primary_time, now, degraded_config_.max_sensor_age) &&
        sensor_status.aoa_primary_valid && isValidComputedAoA(primary_value) &&
        primary_confidence <= 1.0 && primary_confidence >= degraded_config_.min_confidence_threshold) {
        primary.is_valid = true;
        primary.current_value = primary_value;
        primary.last_valid_value = primary_value;
        primary.last_valid_time = primary_time;
        primary.confidence = primary_confidence;
        primary.consecutive_failures = 0;
    } else {
        if (primary.is_valid) {
            markSensorFailed(FEPSensorType::AOA_PRIMARY,
                             "Primary AOA sensor invalid or below confidence threshold");
        }
        primary.is_valid = false;
        primary.confidence = 0.0;
        primary.consecutive_failures++;
    }

    // Secondary AOA sensor
    auto& secondary = sensor_health_[FEPSensorType::AOA_SECONDARY];
    if (sensor_status.aoa_secondary_valid && !secondary_reading_available) {
        secondary.is_valid = false;
        secondary.confidence = 0.0;
        secondary.consecutive_failures = 0;
    } else if (any_aoa_available && isFreshIndependentProbe(
                   state, secondary_time, now, degraded_config_.max_sensor_age) &&
        sensor_status.aoa_secondary_valid && isValidComputedAoA(secondary_value) &&
        secondary_confidence <= 1.0 && secondary_confidence >= degraded_config_.min_confidence_threshold) {
        secondary.is_valid = true;
        secondary.current_value = secondary_value;
        secondary.last_valid_value = secondary_value;
        secondary.last_valid_time = secondary_time;
        secondary.confidence = secondary_confidence;
        secondary.consecutive_failures = 0;
    } else {
        if (secondary.is_valid) {
            markSensorFailed(FEPSensorType::AOA_SECONDARY,
                             "Secondary AOA sensor invalid or unavailable");
        }
        secondary.is_valid = false;
        secondary.confidence = 0.0;
        secondary.consecutive_failures++;
    }

    // Tertiary AOA sensor
    auto& tertiary = sensor_health_[FEPSensorType::AOA_TERTIARY];
    if (!tertiary_reading_available) {
        tertiary.is_valid = false;
        tertiary.confidence = 0.0;
        tertiary.consecutive_failures = 0;
    } else if (any_aoa_available && isFreshIndependentProbe(
                   state, tertiary_time, now, degraded_config_.max_sensor_age) &&
        sensor_status.aoa_tertiary_valid && isValidComputedAoA(tertiary_value) &&
        0.90 >= degraded_config_.min_confidence_threshold) {
        tertiary.is_valid = true;
        tertiary.current_value = tertiary_value;
        tertiary.last_valid_value = tertiary_value;
        tertiary.last_valid_time = tertiary_time;
        tertiary.confidence = 0.90;
        tertiary.consecutive_failures = 0;
    } else {
        if (tertiary.is_valid) {
            markSensorFailed(FEPSensorType::AOA_TERTIARY,
                             "Tertiary AOA sensor invalid or unavailable");
        }
        tertiary.is_valid = false;
        tertiary.confidence = 0.0;
        tertiary.consecutive_failures++;
    }

    // Computed AOA from a validated interface value or aircraft state
    auto& computed = sensor_health_[FEPSensorType::AOA_COMPUTED];
    double computed_aoa = 0.0;
    bool computed_valid = false;
    double computed_confidence = 0.0;

    if (degraded_config_.enable_computed_aoa &&
        isFreshIndependentProbe(state, sample_time, now, degraded_config_.max_sensor_age) &&
        any_aoa_available &&
        sensor_status.aoa_computed_valid &&
        isValidComputedAoA(sensor_status.aoa_computed_deg)) {
        computed_aoa = sensor_status.aoa_computed_deg;
        computed_valid = true;
        computed_confidence = 0.8;
    } else if (degraded_config_.enable_computed_aoa &&
               state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE &&
               deriveAoAFromAircraftState(state, computed_aoa)) {
        computed_valid = true;
        computed_confidence = 0.8;
    }

    if (computed_valid) {
        computed.is_valid = true;
        computed.current_value = computed_aoa;
        computed.last_valid_value = computed_aoa;
        computed.last_valid_time = sample_time;
        computed.confidence = computed_confidence;
        computed.consecutive_failures = 0;
    } else {
        if (computed.is_valid) {
            markSensorFailed(FEPSensorType::AOA_COMPUTED,
                             "Computed AOA sensor invalid or unavailable");
        }
        computed.is_valid = false;
        computed.confidence = 0.0;
        computed.consecutive_failures++;
    }
}

void FEPDegradedModeController::updateAttitudeSensorHealth(const AircraftState& state) {
    auto now = std::chrono::steady_clock::now();
    const auto measurement_time = stateMeasurementTime(state, now);
    const bool measurement_fresh = isFreshIndependentProbe(
        state, measurement_time, now, degraded_config_.max_sensor_age);
    const bool has_independent_attitude_channels =
        state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE;

    // Bank angle primary (from AHRS A)
    auto& bank_primary = sensor_health_[FEPSensorType::BANK_ANGLE_PRIMARY];
    // Assume valid if attitude data is present (would check specific AHRS status)
    bool bank_valid = measurement_fresh && std::isfinite(state.attitude.roll) &&
                      std::abs(state.attitude.roll) <= 90.0;
    if (bank_valid) {
        bank_primary.is_valid = true;
        bank_primary.current_value = state.attitude.roll;
        bank_primary.last_valid_value = state.attitude.roll;
        bank_primary.last_valid_time = measurement_time;
        bank_primary.confidence = 1.0;
        bank_primary.consecutive_failures = 0;
    } else {
        if (bank_primary.is_valid) {
            markSensorFailed(FEPSensorType::BANK_ANGLE_PRIMARY, "Primary bank angle invalid");
        }
        bank_primary.is_valid = false;
        bank_primary.consecutive_failures++;
    }

    // Bank angle secondary (from AHRS B)
    auto& bank_secondary = sensor_health_[FEPSensorType::BANK_ANGLE_SECONDARY];
    // Direct mode retains its legacy paired input assumption. A fused estimate
    // is one accepted state and cannot be counted as two attitude instruments.
    bank_secondary.is_valid = has_independent_attitude_channels && bank_valid;
    if (bank_secondary.is_valid) {
        bank_secondary.current_value = state.attitude.roll;
        bank_secondary.last_valid_value = state.attitude.roll;
        bank_secondary.last_valid_time = measurement_time;
        bank_secondary.confidence = 0.95;
        bank_secondary.consecutive_failures = 0;
    } else {
        bank_secondary.confidence = 0.0;
    }

    // Pitch angle sensors (similar pattern)
    auto& pitch_primary = sensor_health_[FEPSensorType::PITCH_ANGLE_PRIMARY];
    bool pitch_valid = measurement_fresh && std::isfinite(state.attitude.pitch) &&
                       std::abs(state.attitude.pitch) <= 90.0;
    if (pitch_valid) {
        pitch_primary.is_valid = true;
        pitch_primary.current_value = state.attitude.pitch;
        pitch_primary.last_valid_value = state.attitude.pitch;
        pitch_primary.last_valid_time = measurement_time;
        pitch_primary.confidence = 1.0;
        pitch_primary.consecutive_failures = 0;
    } else {
        pitch_primary.is_valid = false;
        pitch_primary.consecutive_failures++;
    }

    auto& pitch_secondary = sensor_health_[FEPSensorType::PITCH_ANGLE_SECONDARY];
    pitch_secondary.is_valid = has_independent_attitude_channels && pitch_valid;
    if (pitch_secondary.is_valid) {
        pitch_secondary.current_value = state.attitude.pitch;
        pitch_secondary.last_valid_value = state.attitude.pitch;
        pitch_secondary.last_valid_time = measurement_time;
        pitch_secondary.confidence = 0.95;
    } else {
        pitch_secondary.confidence = 0.0;
    }

    // Load factor sensors
    auto& load_primary = sensor_health_[FEPSensorType::LOAD_FACTOR_PRIMARY];
    const double load = state.normalLoadFactorG();
    const bool load_valid = measurement_fresh && AircraftState::normalLoadInSensorRange(load);
    if (load_valid) {
        load_primary.is_valid = true;
        load_primary.current_value = load;
        load_primary.last_valid_value = load;
        load_primary.last_valid_time = measurement_time;
        load_primary.confidence = 1.0;
        load_primary.consecutive_failures = 0;
    } else {
        load_primary.is_valid = false;
    }

    auto& load_secondary = sensor_health_[FEPSensorType::LOAD_FACTOR_SECONDARY];
    load_secondary.is_valid = has_independent_attitude_channels && load_valid;
    if (load_secondary.is_valid) {
        load_secondary.current_value = load;
        load_secondary.last_valid_value = load;
        load_secondary.last_valid_time = measurement_time;
        load_secondary.confidence = 0.95;
    } else {
        load_secondary.confidence = 0.0;
    }
}

void FEPDegradedModeController::selectBestAirspeedSource() {
    // Priority: Primary > Secondary > Standby
    std::vector<FEPSensorType> airspeed_sensors = {
        FEPSensorType::AIRSPEED_PRIMARY,
        FEPSensorType::AIRSPEED_SECONDARY,
        FEPSensorType::AIRSPEED_STANDBY
    };

    FEPSensorType best_source = FEPSensorType::AIRSPEED_PRIMARY;
    double best_confidence = 0.0;
    bool found_valid = false;

    for (auto sensor : airspeed_sensors) {
        auto& health = sensor_health_[sensor];
        health.is_in_use = false;

        if (health.is_valid && health.confidence > best_confidence) {
            best_source = sensor;
            best_confidence = health.confidence;
            found_valid = true;
        }
    }

    if (found_valid) {
        sensor_health_[best_source].is_in_use = true;
        degraded_state_.active_airspeed_source = best_source;

        // Check if we switched from primary
        if (best_source != FEPSensorType::AIRSPEED_PRIMARY) {
            degraded_state_.airspeed_degraded = true;
            last_switchover_time_ = std::chrono::steady_clock::now();

            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "Airspeed source switched to " + sensorTypeToString(best_source)
                          + " (SR FEP 06 degraded mode)");
        } else {
            degraded_state_.airspeed_degraded = false;
        }
    } else {
        degraded_state_.airspeed_degraded = true;
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "No valid airspeed sensor available - protection degraded");
    }
}

void FEPDegradedModeController::selectBestAOASource() {
    // Priority: Primary > Secondary > Tertiary > Computed
    std::vector<FEPSensorType> aoa_sensors = {
        FEPSensorType::AOA_PRIMARY,
        FEPSensorType::AOA_SECONDARY,
        FEPSensorType::AOA_TERTIARY,
        FEPSensorType::AOA_COMPUTED
    };

    FEPSensorType best_source = FEPSensorType::AOA_PRIMARY;
    double best_confidence = 0.0;
    bool found_valid = false;

    for (auto sensor : aoa_sensors) {
        auto& health = sensor_health_[sensor];
        health.is_in_use = false;

        if (health.is_valid && health.confidence > best_confidence) {
            best_source = sensor;
            best_confidence = health.confidence;
            found_valid = true;
        }
    }

    if (found_valid) {
        sensor_health_[best_source].is_in_use = true;
        degraded_state_.active_aoa_source = best_source;

        if (best_source != FEPSensorType::AOA_PRIMARY) {
            degraded_state_.aoa_degraded = true;
            last_switchover_time_ = std::chrono::steady_clock::now();

            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "AOA source switched to " + sensorTypeToString(best_source)
                          + " (SR FEP 06 degraded mode)");
        } else {
            degraded_state_.aoa_degraded = false;
        }
    } else {
        degraded_state_.aoa_degraded = true;
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "No valid AOA sensor available - protection degraded");
    }
}

void FEPDegradedModeController::selectBestBankAngleSource() {
    std::vector<FEPSensorType> bank_sensors = {
        FEPSensorType::BANK_ANGLE_PRIMARY,
        FEPSensorType::BANK_ANGLE_SECONDARY
    };

    FEPSensorType best_source = FEPSensorType::BANK_ANGLE_PRIMARY;
    double best_confidence = 0.0;
    bool found_valid = false;

    for (auto sensor : bank_sensors) {
        auto& health = sensor_health_[sensor];
        health.is_in_use = false;

        if (health.is_valid && health.confidence > best_confidence) {
            best_source = sensor;
            best_confidence = health.confidence;
            found_valid = true;
        }
    }

    if (found_valid) {
        sensor_health_[best_source].is_in_use = true;
        degraded_state_.active_bank_source = best_source;

        if (best_source != FEPSensorType::BANK_ANGLE_PRIMARY) {
            degraded_state_.bank_angle_degraded = true;
            last_switchover_time_ = std::chrono::steady_clock::now();

            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "Bank angle source switched to " + sensorTypeToString(best_source)
                          + " (SR FEP 06 degraded mode)");
        } else {
            degraded_state_.bank_angle_degraded = false;
        }
    } else {
        degraded_state_.bank_angle_degraded = true;
    }
}

void FEPDegradedModeController::updateFusedSensorValues(const AircraftState& state) {
    auto now = std::chrono::steady_clock::now();
    fused_values_.timestamp = now;

    if (state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE) {
        // Probe selection is diagnostic. The publication supplies the control values.
        fused_values_.timestamp = state.timestamp;
        const double estimate_quality = acceptedEstimateQuality(state);
        const bool estimate_fresh = AircraftStatePublisher::isFreshForControl(state, now);
        const bool quality_available = estimate_quality > 0.0;
        const auto& status = state.sensor_status;
        const bool critical_sensors_valid =
            AircraftStatePublisher::hasValidCriticalSensors(state);

        fused_values_.airspeed_kts = state.airspeed;
        fused_values_.airspeed_confidence = estimate_quality;
        fused_values_.airspeed_valid = estimate_fresh && quality_available &&
            status.any_airspeed_valid && isValidAirspeed(state.airspeed);
        fused_values_.airspeed_source = FEPSensorType::FUSED_STATE_ESTIMATE;

        fused_values_.aoa_deg = state.angle_of_attack;
        fused_values_.aoa_confidence = estimate_quality;
        fused_values_.aoa_valid = estimate_fresh && quality_available &&
            status.any_aoa_valid && !status.all_aoa_invalid &&
            isValidComputedAoA(state.angle_of_attack);
        fused_values_.aoa_source = FEPSensorType::FUSED_STATE_ESTIMATE;

        fused_values_.bank_angle_deg = state.attitude.roll;
        fused_values_.bank_angle_confidence = estimate_quality;
        fused_values_.bank_angle_valid = estimate_fresh && quality_available &&
            std::isfinite(state.attitude.roll) && std::abs(state.attitude.roll) <= 90.0;
        fused_values_.bank_source = FEPSensorType::FUSED_STATE_ESTIMATE;

        fused_values_.pitch_angle_deg = state.attitude.pitch;
        fused_values_.pitch_angle_confidence = estimate_quality;
        fused_values_.pitch_valid = estimate_fresh && quality_available &&
            std::isfinite(state.attitude.pitch) && std::abs(state.attitude.pitch) <= 90.0;
        fused_values_.pitch_source = FEPSensorType::FUSED_STATE_ESTIMATE;

        const double load_factor = state.normalLoadFactorG();
        fused_values_.load_factor_g = load_factor;
        fused_values_.load_factor_confidence = estimate_quality;
        fused_values_.load_factor_valid = estimate_fresh && quality_available &&
            AircraftState::normalLoadInSensorRange(load_factor);
        fused_values_.load_factor_source = FEPSensorType::FUSED_STATE_ESTIMATE;

        fused_values_.all_critical_valid = fused_values_.airspeed_valid &&
            fused_values_.aoa_valid && fused_values_.bank_angle_valid &&
            fused_values_.pitch_valid;
        const int accepted_airspeed_count = std::max(
            fused_values_.airspeed_valid ? 1 : 0,
            countValidSensors({FEPSensorType::AIRSPEED_PRIMARY,
                               FEPSensorType::AIRSPEED_SECONDARY,
                               FEPSensorType::AIRSPEED_STANDBY}));
        const int fresh_physical_aoa_count = countValidSensors({
            FEPSensorType::AOA_PRIMARY,
            FEPSensorType::AOA_SECONDARY,
            FEPSensorType::AOA_TERTIARY});
        const int accepted_aoa_count = std::max(
            fused_values_.aoa_valid ? 1 : 0,
            std::min(status.countValidPhysicalAoASensors(), fresh_physical_aoa_count) +
                countValidSensors({FEPSensorType::AOA_COMPUTED}));
        const int accepted_attitude_count = fused_values_.bank_angle_valid && fused_values_.pitch_valid ? 1 : 0;
        fused_values_.protection_feasible = critical_sensors_valid &&
            fused_values_.all_critical_valid &&
            accepted_airspeed_count >= degraded_config_.min_airspeed_sensors &&
            accepted_aoa_count >= degraded_config_.min_aoa_sensors &&
            accepted_attitude_count >= degraded_config_.min_attitude_sensors;
        return;
    }

    // Airspeed
    auto& airspeed_source = sensor_health_[degraded_state_.active_airspeed_source];
    if (airspeed_source.is_valid) {
        fused_values_.airspeed_kts = airspeed_source.current_value;
        fused_values_.airspeed_confidence = airspeed_source.confidence;
        fused_values_.airspeed_valid = true;
        fused_values_.airspeed_source = degraded_state_.active_airspeed_source;
    } else {
        // Try to use last valid value with reduced confidence
        fused_values_.airspeed_kts = airspeed_source.last_valid_value;
        fused_values_.airspeed_confidence = 0.3;
        fused_values_.airspeed_valid = false;
    }

    // AOA
    auto& aoa_source = sensor_health_[degraded_state_.active_aoa_source];
    if (aoa_source.is_valid) {
        fused_values_.aoa_deg = aoa_source.current_value;
        fused_values_.aoa_confidence = aoa_source.confidence;
        fused_values_.aoa_valid = true;
        fused_values_.aoa_source = degraded_state_.active_aoa_source;
    } else {
        fused_values_.aoa_deg = aoa_source.last_valid_value;
        fused_values_.aoa_confidence = 0.3;
        fused_values_.aoa_valid = false;
    }

    // Bank Angle
    auto& bank_source = sensor_health_[degraded_state_.active_bank_source];
    if (bank_source.is_valid) {
        fused_values_.bank_angle_deg = bank_source.current_value;
        fused_values_.bank_angle_confidence = bank_source.confidence;
        fused_values_.bank_angle_valid = true;
        fused_values_.bank_source = degraded_state_.active_bank_source;
    } else {
        fused_values_.bank_angle_deg = bank_source.last_valid_value;
        fused_values_.bank_angle_confidence = 0.3;
        fused_values_.bank_angle_valid = false;
    }

    // Pitch Angle
    auto& pitch_source = sensor_health_[degraded_state_.active_pitch_source];
    if (pitch_source.is_valid) {
        fused_values_.pitch_angle_deg = pitch_source.current_value;
        fused_values_.pitch_angle_confidence = pitch_source.confidence;
        fused_values_.pitch_valid = true;
        fused_values_.pitch_source = degraded_state_.active_pitch_source;
    } else {
        fused_values_.pitch_angle_deg = pitch_source.last_valid_value;
        fused_values_.pitch_angle_confidence = 0.3;
        fused_values_.pitch_valid = false;
    }

    // Load Factor
    auto& load_source = sensor_health_[degraded_state_.active_load_factor_source];
    if (load_source.is_valid) {
        fused_values_.load_factor_g = load_source.current_value;
        fused_values_.load_factor_confidence = load_source.confidence;
        fused_values_.load_factor_valid = true;
        fused_values_.load_factor_source = degraded_state_.active_load_factor_source;
    } else {
        fused_values_.load_factor_g = 1.0;  // Default to 1g
        fused_values_.load_factor_confidence = 0.3;
        fused_values_.load_factor_valid = false;
    }

    // Determine overall validity
    // Critical sensors: airspeed, AOA, bank angle
    fused_values_.all_critical_valid = fused_values_.airspeed_valid &&
                                       fused_values_.aoa_valid &&
                                       fused_values_.bank_angle_valid;

    // Check if protection is feasible
    int valid_airspeed_count = countValidSensors({
        FEPSensorType::AIRSPEED_PRIMARY,
        FEPSensorType::AIRSPEED_SECONDARY,
        FEPSensorType::AIRSPEED_STANDBY
    });

    int valid_aoa_count = countValidSensors({
        FEPSensorType::AOA_PRIMARY,
        FEPSensorType::AOA_SECONDARY,
        FEPSensorType::AOA_TERTIARY,
        FEPSensorType::AOA_COMPUTED
    });

    int valid_attitude_count = countValidSensors({
        FEPSensorType::BANK_ANGLE_PRIMARY,
        FEPSensorType::BANK_ANGLE_SECONDARY
    });

    fused_values_.protection_feasible =
        (valid_airspeed_count >= degraded_config_.min_airspeed_sensors) &&
        (valid_aoa_count >= degraded_config_.min_aoa_sensors) &&
        (valid_attitude_count >= degraded_config_.min_attitude_sensors);
}

void FEPDegradedModeController::updateDegradedModeState() {
    auto now = std::chrono::steady_clock::now();

    // Update failed/degraded sensor lists
    degraded_state_.failed_sensors.clear();
    degraded_state_.degraded_sensors.clear();

    for (const auto& [type, health] : sensor_health_) {
        if (!health.is_valid && health.is_primary) {
            degraded_state_.failed_sensors.push_back(type);
        } else if (health.is_valid && health.is_in_use && health.confidence < 0.9) {
            degraded_state_.degraded_sensors.push_back(type);
        }
    }

    // Determine if in degraded mode
    degraded_state_.is_degraded = !fused_values_.protection_feasible ||
                                   !degraded_state_.failed_sensors.empty() ||
                                   !degraded_state_.degraded_sensors.empty() ||
                                   degraded_state_.airspeed_degraded ||
                                   degraded_state_.aoa_degraded ||
                                   degraded_state_.bank_angle_degraded ||
                                   degraded_state_.pitch_angle_degraded ||
                                   degraded_state_.load_factor_degraded;

    // Calculate severity
    degraded_state_.severity = calculateSeverity();

    // Determine protection availability
    degraded_state_.protection_available = fused_values_.protection_feasible;

    // Determine if crew alert required
    degraded_state_.crew_alert_required =
        (degraded_state_.severity >= DegradedModeSeverity::MODERATE) ||
        (!degraded_state_.failed_sensors.empty() && degraded_config_.alert_on_single_failure);

    // Update timing in degraded mode
    if (degraded_state_.is_degraded) {
        if (!previous_state_.is_degraded) {
            // Just entered degraded mode
            degraded_state_.degraded_mode_entry_time = now;
        }
        degraded_state_.time_in_degraded_mode =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                now - degraded_state_.degraded_mode_entry_time);
    } else {
        degraded_state_.time_in_degraded_mode = std::chrono::milliseconds{0};
    }

    // Generate summary
    std::ostringstream summary;
    if (degraded_state_.is_degraded) {
        summary << "DEGRADED MODE (" << severityToString(degraded_state_.severity) << "): ";
        if (!degraded_state_.failed_sensors.empty()) {
            summary << "Failed: ";
            for (size_t i = 0; i < degraded_state_.failed_sensors.size(); ++i) {
                if (i > 0) summary << ", ";
                summary << sensorTypeToString(degraded_state_.failed_sensors[i]);
            }
        }
        summary << " | Protection: " << (degraded_state_.protection_available ? "AVAILABLE" : "DEGRADED");
    } else {
        summary << "NORMAL: All sensors operational";
    }
    degraded_state_.summary = summary.str();
}

DegradedModeSeverity FEPDegradedModeController::calculateSeverity() const {
    if (!fused_values_.protection_feasible) {
        return DegradedModeSeverity::CRITICAL;
    }

    int failed_count = static_cast<int>(degraded_state_.failed_sensors.size());
    bool critical_sensor_failed = false;

    for (auto sensor : degraded_state_.failed_sensors) {
        // Check if a primary sensor is failed
        if (sensor == FEPSensorType::AIRSPEED_PRIMARY ||
            sensor == FEPSensorType::AOA_PRIMARY ||
            sensor == FEPSensorType::BANK_ANGLE_PRIMARY) {
            critical_sensor_failed = true;
        }
    }

    if (failed_count >= 3 || !fused_values_.all_critical_valid) {
        return DegradedModeSeverity::SEVERE;
    } else if (failed_count >= 2 || critical_sensor_failed) {
        return DegradedModeSeverity::MODERATE;
    } else if (failed_count >= 1) {
        return DegradedModeSeverity::MINOR;
    }

    return DegradedModeSeverity::NORMAL;
}

int FEPDegradedModeController::countValidSensors(
    std::initializer_list<FEPSensorType> sensors) const {
    int count = 0;
    for (auto sensor : sensors) {
        auto it = sensor_health_.find(sensor);
        if (it != sensor_health_.end() && it->second.is_valid) {
            count++;
        }
    }
    return count;
}

void FEPDegradedModeController::markSensorFailed(FEPSensorType sensor_type,
                                                  const std::string& reason) {
    auto& health = sensor_health_[sensor_type];
    health.is_valid = false;
    health.failure_reason = reason;
    health.failure_time = std::chrono::steady_clock::now();
    health.total_failures++;

    AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                  "Sensor failure: " + sensorTypeToString(sensor_type)
                  + " " + reason + " (SR FEP 06 failover active)");

    // Invoke sensor failure callback
    if (sensor_failure_callback_) {
        sensor_failure_callback_(sensor_type, reason);
    }

    // Update statistics
    {
        std::lock_guard<std::mutex> stats_lock(stats_mutex_);
        statistics_.total_sensor_failures++;

        switch (sensor_type) {
            case FEPSensorType::AIRSPEED_PRIMARY:
            case FEPSensorType::AIRSPEED_SECONDARY:
            case FEPSensorType::AIRSPEED_STANDBY:
                statistics_.airspeed_failures++;
                break;
            case FEPSensorType::AOA_PRIMARY:
            case FEPSensorType::AOA_SECONDARY:
            case FEPSensorType::AOA_TERTIARY:
            case FEPSensorType::AOA_COMPUTED:
                statistics_.aoa_failures++;
                break;
            case FEPSensorType::BANK_ANGLE_PRIMARY:
            case FEPSensorType::BANK_ANGLE_SECONDARY:
                statistics_.bank_angle_failures++;
                break;
            default:
                break;
        }
    }
}

void FEPDegradedModeController::updateStatistics() {
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);

    // Update degraded mode statistics
    if (degraded_state_.is_degraded && !previous_state_.is_degraded) {
        statistics_.degraded_mode_entries++;
    }

    // Track protection continuation
    if (degraded_state_.is_degraded && degraded_state_.protection_available) {
        statistics_.protection_continuations++;
    }

    // Update switchover timing
    if (last_switchover_time_ > previous_state_.degraded_mode_entry_time) {
        auto switchover_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - last_switchover_time_);
        double switchover_ms = static_cast<double>(switchover_duration.count());

        if (statistics_.successful_failovers == 0) {
            statistics_.avg_switchover_time_ms = switchover_ms;
        } else {
            statistics_.avg_switchover_time_ms =
                (statistics_.avg_switchover_time_ms * statistics_.successful_failovers + switchover_ms) /
                (statistics_.successful_failovers + 1);
        }
        statistics_.max_switchover_time_ms = std::max(statistics_.max_switchover_time_ms, switchover_ms);
        statistics_.successful_failovers++;
    }

    // Update timing in degraded mode
    if (degraded_state_.is_degraded) {
        double time_ms = static_cast<double>(degraded_state_.time_in_degraded_mode.count());
        statistics_.max_time_in_degraded_mode_ms = std::max(
            statistics_.max_time_in_degraded_mode_ms, time_ms);

        if (statistics_.degraded_mode_entries > 0) {
            statistics_.avg_time_in_degraded_mode_ms =
                (statistics_.avg_time_in_degraded_mode_ms * (statistics_.degraded_mode_entries - 1) + time_ms) /
                statistics_.degraded_mode_entries;
        }
    }

    // Update protection availability
    if (!degraded_state_.protection_available && previous_protection_available_) {
        statistics_.protection_loss_events++;
    }

    statistics_.timing_violations = timing_violations_.load();
}

void FEPDegradedModeController::invokeCallbacks() {
    // Check if degraded mode state changed
    if (degraded_state_.is_degraded != previous_state_.is_degraded ||
        degraded_state_.severity != previous_state_.severity) {
        if (degraded_mode_callback_) {
            degraded_mode_callback_(degraded_state_);
        }
    }

    // Check if protection availability changed
    if (protection_available_ != previous_protection_available_) {
        if (protection_status_callback_) {
            std::string reason = protection_available_ ?
                "Protection restored" : "Protection degraded - insufficient sensors";
            protection_status_callback_(protection_available_, reason);
        }
    }
}

FEPFusedSensorValues FEPDegradedModeController::getFusedSensorValues() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fused_values_;
}

FEPDegradedModeState FEPDegradedModeController::getDegradedModeState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return degraded_state_;
}

bool FEPDegradedModeController::isProtectionAvailable() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return protection_available_;
}

bool FEPDegradedModeController::isInDegradedMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return degraded_state_.is_degraded;
}

FEPSensorHealth FEPDegradedModeController::getSensorHealth(FEPSensorType sensor_type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = sensor_health_.find(sensor_type);
    if (it != sensor_health_.end()) {
        return it->second;
    }
    FEPSensorHealth invalid;
    invalid.sensor_type = sensor_type;
    invalid.is_valid = false;
    invalid.failure_reason = "Sensor not found";
    return invalid;
}

std::vector<FEPSensorHealth> FEPDegradedModeController::getAllSensorHealth() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<FEPSensorHealth> result;
    for (const auto& [type, health] : sensor_health_) {
        result.push_back(health);
    }
    return result;
}

FEPDegradedModeStatistics FEPDegradedModeController::getStatistics() const {
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    return statistics_;
}

void FEPDegradedModeController::setDegradedModeCallback(DegradedModeCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    degraded_mode_callback_ = callback;
}

void FEPDegradedModeController::setSensorFailureCallback(SensorFailureCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    sensor_failure_callback_ = callback;
}

void FEPDegradedModeController::setProtectionStatusCallback(ProtectionStatusCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    protection_status_callback_ = callback;
}

void FEPDegradedModeController::forceSensorFailure(FEPSensorType sensor_type,
                                                    const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    previous_state_ = degraded_state_;
    previous_protection_available_ = protection_available_;
    markSensorFailed(sensor_type, reason);

    selectBestAirspeedSource();
    selectBestAOASource();
    selectBestBankAngleSource();
    if (has_last_state_) {
        updateFusedSensorValues(last_state_);
    }
    updateDegradedModeState();
    protection_available_ = degraded_state_.protection_available;
    updateStatistics();
    invokeCallbacks();
}

StatusCode FEPDegradedModeController::restoreSensor(FEPSensorType sensor_type) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = sensor_health_.find(sensor_type);
    if (it == sensor_health_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    if (has_last_state_ &&
        last_state_.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE) {
        const auto now = std::chrono::steady_clock::now();
        if (!AircraftStatePublisher::isFreshForControl(last_state_, now)) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        if (!AircraftStatePublisher::hasValidCriticalSensors(last_state_)) {
            return StatusCode::ERROR_SENSOR_FAILURE;
        }
        // Only a fresh publication can restore a rejected source.
        return it->second.is_valid ? StatusCode::OK : StatusCode::ERROR_INVALID_STATE;
    }

    it->second.is_valid = true;
    it->second.consecutive_failures = 0;
    it->second.failure_reason.clear();
    it->second.confidence = it->second.is_primary ? 1.0 : 0.95;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "Sensor restored: " + sensorTypeToString(sensor_type));

    return StatusCode::OK;
}

StatusCode FEPDegradedModeController::runSelfTest() {
    // Verify all sensor entries exist
    if (sensor_health_.size() < 10) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Verify primary sensors exist for critical parameters
    std::vector<FEPSensorType> required_primaries = {
        FEPSensorType::AIRSPEED_PRIMARY,
        FEPSensorType::AOA_PRIMARY,
        FEPSensorType::BANK_ANGLE_PRIMARY
    };

    for (auto sensor : required_primaries) {
        if (sensor_health_.find(sensor) == sensor_health_.end()) {
            return StatusCode::ERROR_SELF_TEST_FAILURE;
        }
    }

    return StatusCode::OK;
}

std::string FEPDegradedModeController::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);

    std::ostringstream report;

    report << "=================================================================\n";
    report << "FEP DEGRADED MODE CONTROLLER CERTIFICATION REPORT\n";
    report << "=================================================================\n\n";

    report << "REQUIREMENT COMPLIANCE: SR-FEP-06\n";
    report << "-----------------------------------------------------------------\n";
    report << "The system shall maintain protection capability in the presence of\n";
    report << "single sensor failures.\n\n";

    report << "Current State:\n";
    report << "  Degraded Mode: " << (degraded_state_.is_degraded ? "YES" : "NO") << "\n";
    report << "  Severity: " << severityToString(degraded_state_.severity) << "\n";
    report << "  Protection Available: " << (protection_available_ ? "YES" : "NO") << "\n\n";

    report << "Sensor Status:\n";
    for (const auto& [type, health] : sensor_health_) {
        if (health.is_primary) {
            report << "  " << sensorTypeToString(type) << ": "
                   << (health.is_valid ? "VALID" : "FAILED");
            if (health.is_in_use) report << " [IN USE]";
            if (!health.is_valid) report << " (" << health.failure_reason << ")";
            report << "\n";
        }
    }
    report << "\n";

    report << "Active Sources:\n";
    report << "  Airspeed: " << sensorTypeToString(degraded_state_.active_airspeed_source) << "\n";
    report << "  AOA: " << sensorTypeToString(degraded_state_.active_aoa_source) << "\n";
    report << "  Bank Angle: " << sensorTypeToString(degraded_state_.active_bank_source) << "\n\n";

    report << "Statistics:\n";
    report << "  Total Sensor Failures: " << statistics_.total_sensor_failures << "\n";
    report << "  Degraded Mode Entries: " << statistics_.degraded_mode_entries << "\n";
    report << "  Protection Continuations: " << statistics_.protection_continuations << "\n";
    report << "  Successful Failovers: " << statistics_.successful_failovers << "\n";
    report << "  Average Switchover Time: " << std::fixed << std::setprecision(2)
           << statistics_.avg_switchover_time_ms << " ms\n";
    report << "  Max Switchover Time: " << statistics_.max_switchover_time_ms << " ms\n";
    report << "  Timing Violations: " << statistics_.timing_violations << "\n\n";

    // Compliance summary
    bool compliant = protection_available_ &&
                     statistics_.timing_violations == 0 &&
                     statistics_.max_switchover_time_ms <=
                         static_cast<double>(degraded_config_.max_switchover_time.count());

    report << "SR-FEP-06 COMPLIANCE: " << (compliant ? "PASS" : "REVIEW REQUIRED") << "\n";
    report << "=================================================================\n";

    return report.str();
}

bool FEPDegradedModeController::meetsTimingRequirements() const {
    return timing_violations_.load() == 0;
}

// Factory function
std::unique_ptr<FEPDegradedModeController> createDegradedModeController(
    const AircraftConfiguration& config) {
    return std::make_unique<FEPDegradedModeController>(config);
}

} // namespace ap
