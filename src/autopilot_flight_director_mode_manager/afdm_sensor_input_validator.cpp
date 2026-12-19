#include "afdm_sensor_input_validator.h"
#include "aircraft_state_publisher.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ap {

// Physical constants for validation calculations
namespace {
    // Standard atmosphere constants
    constexpr double SEA_LEVEL_PRESSURE_HPA = 1013.25;
    constexpr double STANDARD_LAPSE_RATE_C_PER_FT = -0.00198;  // degrees C per foot
    constexpr double SEA_LEVEL_TEMP_K = 288.15;
    constexpr double KNOTS_TO_FPS = 1.68781;  // Feet per second per knot
    constexpr double FPM_TO_FPS = 1.0 / 60.0;  // Feet per second per fpm

    // Small value for floating point comparisons
    constexpr double EPSILON = 1e-6;

    // Normalization factor for angle differences
    double normalizeAngleDiff(double diff) {
        while (diff > 180.0) diff -= 360.0;
        while (diff < -180.0) diff += 360.0;
        return std::abs(diff);
    }
}

AFDMSensorInputValidator::AFDMSensorInputValidator()
    : config_()
    , initialized_(false) {
}

AFDMSensorInputValidator::AFDMSensorInputValidator(const ValidationConfig& config)
    : config_(config)
    , initialized_(false) {
}

StatusCode AFDMSensorInputValidator::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Clear state history
    state_history_.clear();

    // Reset statistics
    statistics_ = ValidationStatistics{};

    // Reset consecutive failure counter
    consecutive_failures_ = 0;

    // Initialize last result
    last_result_ = ValidationResult{};
    last_result_.all_valid = true;
    last_result_.critical_valid = true;
    last_result_.overall_confidence = 1.0;

    initialized_ = true;

    return StatusCode::SUCCESS;
}

AFDMSensorInputValidator::ValidationResult
AFDMSensorInputValidator::validateAircraftState(const AircraftState& state) {
    // AP_REQUIREMENT_TRACE: IR-AFDM-06, SR-FCC-03, DR-SIF-01
    // Independent sensor validation per IR-AFDM-06
    // 100ms timing requirement per SR-FCC-03
    // Range, rate, and cross-check validation per DR-SIF-01

    auto validation_start = std::chrono::steady_clock::now();
    ValidationResult result;
    result.validation_timestamp = validation_start;
    result.all_valid = true;
    result.critical_valid = true;
    result.overall_confidence = 1.0;

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        result.all_valid = false;
        result.critical_valid = false;
        result.failures.push_back(ValidationFailureType::NONE);
        result.failure_descriptions.push_back("Validator not initialized");
        return result;
    }

    // Scheduled tasks may run close together despite observing different
    // acquisitions. Use measurement intervals for published data and keep
    // callback timing only for direct inputs without a publication clock.
    const bool published = state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE;
    const bool fresh_at_receipt = isSampleCurrentUnlocked(state, validation_start);
    const bool same_clock = !state_history_.empty() &&
        published == (state_history_.back().state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE);
    const auto& previous_state = same_clock ? state_history_.back().state : state;
    double dt_seconds = 0.0;
    bool ordered = true;
    if (same_clock && fresh_at_receipt) {
        const auto sample_time = published ? state.timestamp : validation_start;
        dt_seconds = std::chrono::duration<double>(
            sample_time - state_history_.back().timestamp).count();
        if (published) {
            ordered = dt_seconds >= EPSILON;
        } else {
            dt_seconds = std::clamp(dt_seconds, 0.001, 1.0);
        }
    }
    const bool compare_to_history = same_clock && fresh_at_receipt && ordered &&
                                    (published || last_result_.all_valid);

    // =========================================================================
    // Range Validation per DR-SIF-01
    // =========================================================================

    // Airspeed range validation
    result.airspeed_validation = validateRange(
        "airspeed",
        state.airspeed,
        config_.min_airspeed_kts,
        config_.max_airspeed_kts);
    if (!result.airspeed_validation.valid) {
        result.critical_valid = false;
        result.failures.push_back(ValidationFailureType::RANGE_EXCEEDED);
        result.failure_descriptions.push_back(
            "Airspeed out of range: " + std::to_string(state.airspeed) + " kts");
    }

    // Altitude range validation
    result.altitude_validation = validateRange(
        "altitude",
        state.altitude,
        config_.min_altitude_ft,
        config_.max_altitude_ft);
    if (!result.altitude_validation.valid) {
        result.critical_valid = false;
        result.failures.push_back(ValidationFailureType::RANGE_EXCEEDED);
        result.failure_descriptions.push_back(
            "Altitude out of range: " + std::to_string(state.altitude) + " ft");
    }

    // Attitude range validation
    result.attitude_pitch_validation = validateRange(
        "pitch",
        state.attitude.pitch,
        -config_.max_pitch_deg,
        config_.max_pitch_deg);
    if (!result.attitude_pitch_validation.valid) {
        result.critical_valid = false;
        result.failures.push_back(ValidationFailureType::RANGE_EXCEEDED);
        result.failure_descriptions.push_back(
            "Pitch out of range: " + std::to_string(state.attitude.pitch) + " deg");
    }

    result.attitude_roll_validation = validateRange(
        "roll",
        state.attitude.roll,
        -config_.max_roll_deg,
        config_.max_roll_deg);
    if (!result.attitude_roll_validation.valid) {
        result.critical_valid = false;
        result.failures.push_back(ValidationFailureType::RANGE_EXCEEDED);
        result.failure_descriptions.push_back(
            "Roll out of range: " + std::to_string(state.attitude.roll) + " deg");
    }

    result.attitude_yaw_validation = validateRange(
        "yaw",
        state.attitude.yaw,
        -180.0,
        180.0);

    // Angle of attack range validation
    result.angle_of_attack_validation = validateRange(
        "aoa",
        state.angle_of_attack,
        config_.min_aoa_deg,
        config_.max_aoa_deg);
    if (!result.angle_of_attack_validation.valid) {
        result.critical_valid = false;
        result.failures.push_back(ValidationFailureType::RANGE_EXCEEDED);
        result.failure_descriptions.push_back(
            "AoA out of range: " + std::to_string(state.angle_of_attack) + " deg");
    }

    // Angular rate range validation
    result.pitch_rate_validation = validateRange(
        "pitch_rate",
        state.pitch_rate,
        -config_.max_pitch_rate_deg_per_s,
        config_.max_pitch_rate_deg_per_s);

    result.roll_rate_validation = validateRange(
        "roll_rate",
        state.roll_rate,
        -config_.max_roll_rate_deg_per_s,
        config_.max_roll_rate_deg_per_s);

    result.yaw_rate_validation = validateRange(
        "yaw_rate",
        state.yaw_rate,
        -config_.max_yaw_rate_deg_per_s,
        config_.max_yaw_rate_deg_per_s);

    // Vertical speed range validation
    result.vertical_speed_validation = validateRange(
        "vertical_speed",
        state.vertical_speed,
        -config_.max_vertical_speed_fpm,
        config_.max_vertical_speed_fpm);
    if (!result.vertical_speed_validation.valid) {
        result.failures.push_back(ValidationFailureType::RANGE_EXCEEDED);
        result.failure_descriptions.push_back(
            "Vertical speed out of range: " + std::to_string(state.vertical_speed) + " fpm");
    }

    // Ground speed range validation
    result.ground_speed_validation = validateRange(
        "ground_speed",
        state.ground_speed,
        0.0,
        config_.max_airspeed_kts + 200.0);  // Allow for tailwind

    // Heading range validation
    result.heading_validation = validateRange(
        "heading",
        state.heading,
        0.0,
        360.0);

    // =========================================================================
    // Rate of Change Validation per DR-SIF-01
    // =========================================================================

    if (compare_to_history) {
        // Airspeed rate validation
        auto airspeed_rate_result = validateRateOfChange(
            "airspeed",
            state.airspeed,
            previous_state.airspeed,
            dt_seconds,
            config_.max_airspeed_rate_kts_per_s);
        if (!airspeed_rate_result.valid) {
            result.failures.push_back(ValidationFailureType::RATE_EXCEEDED);
            result.failure_descriptions.push_back(
                "Airspeed rate exceeded: " + airspeed_rate_result.failure_reason);
        }

        // Altitude rate validation (vs vertical speed)
        double measured_altitude_rate = (state.altitude - previous_state.altitude) / dt_seconds * 60.0;
        if (std::abs(measured_altitude_rate) > config_.max_altitude_rate_ft_per_s * 60.0 * 1.5) {
            result.failures.push_back(ValidationFailureType::RATE_EXCEEDED);
            result.failure_descriptions.push_back(
                "Altitude rate physically impossible: " + std::to_string(measured_altitude_rate) + " fpm");
        }

        // AoA rate validation
        auto aoa_rate_result = validateRateOfChange(
            "aoa",
            state.angle_of_attack,
            previous_state.angle_of_attack,
            dt_seconds,
            config_.max_aoa_rate_deg_per_s);
        if (!aoa_rate_result.valid) {
            result.failures.push_back(ValidationFailureType::RATE_EXCEEDED);
            result.failure_descriptions.push_back(
                "AoA rate exceeded: " + aoa_rate_result.failure_reason);
        }

        // Check for frozen data
        if (checkForFrozenData("airspeed", state.airspeed, previous_state.airspeed, dt_seconds) &&
            state.airspeed > 50.0) {  // Only flag frozen if not on ground
            result.failures.push_back(ValidationFailureType::DATA_FROZEN);
            result.failure_descriptions.push_back("Airspeed data appears frozen");
        }

        if (checkForFrozenData("altitude", state.altitude, previous_state.altitude, dt_seconds) &&
            std::abs(state.vertical_speed) > 500.0) {  // Altitude should change if VS > 500 fpm
            result.failures.push_back(ValidationFailureType::DATA_FROZEN);
            result.failure_descriptions.push_back("Altitude data appears frozen despite vertical speed");
        }
    }

    // =========================================================================
    // Cross-Check Consistency Validation per DR-SIF-01
    // =========================================================================

    // Airspeed vs altitude consistency (standard atmosphere check)
    result.airspeed_altitude_consistent = validateAirspeedAltitudeConsistency(
        state.airspeed,
        state.altitude,
        state.temperature_c);
    if (!result.airspeed_altitude_consistent) {
        result.failures.push_back(ValidationFailureType::CONSISTENCY_FAILED);
        result.failure_descriptions.push_back(
            "Airspeed inconsistent with altitude per standard atmosphere");
    }

    const bool all_aoa_channels_invalid =
        !state.sensor_status.aoa_primary_valid &&
        !state.sensor_status.aoa_secondary_valid &&
        !state.sensor_status.aoa_tertiary_valid &&
        !state.sensor_status.aoa_computed_valid;
    const bool all_airspeed_channels_invalid =
        !state.sensor_status.airspeed_primary_valid &&
        !state.sensor_status.airspeed_secondary_valid &&
        !state.sensor_status.hasValidStandbyAirspeed();
    const bool critical_sensor_status_invalid =
        state.sensor_validity_flags == 0U ||
        state.sensor_status.all_aoa_invalid ||
        !state.sensor_status.any_aoa_valid ||
        !state.sensor_status.any_airspeed_valid ||
        all_aoa_channels_invalid ||
        all_airspeed_channels_invalid;
    if (critical_sensor_status_invalid) {
        result.critical_valid = false;
        result.failures.push_back(ValidationFailureType::SENSOR_STATUS_INVALID);
        result.failure_descriptions.push_back(
            "Critical sensor status indicates unavailable flight data");
    }

    // Attitude vs angular rate consistency
    if (compare_to_history) {
        result.attitude_rate_consistent = validateAttitudeRateConsistency(
            state.attitude,
            state.pitch_rate,
            state.roll_rate,
            state.yaw_rate,
            dt_seconds);
        if (!result.attitude_rate_consistent) {
            result.failures.push_back(ValidationFailureType::CONSISTENCY_FAILED);
            result.failure_descriptions.push_back(
                "Attitude change inconsistent with angular rates");
        }
    }

    // Vertical speed vs pitch angle consistency
    if (state.airspeed > 80.0) {  // Only check in flight
        result.vertical_speed_pitch_consistent = validateVerticalSpeedPitchConsistency(
            state.vertical_speed,
            state.attitude.pitch,
            state.airspeed);
        if (!result.vertical_speed_pitch_consistent) {
            result.failures.push_back(ValidationFailureType::PHYSICS_VIOLATION);
            result.failure_descriptions.push_back(
                "Vertical speed inconsistent with pitch angle and airspeed");
        }
    }

    // Ground track vs heading consistency
    if (state.ground_speed > 50.0 && state.airspeed > 50.0) {
        const bool missing_track = state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
                                   !state.track_valid;
        result.ground_track_heading_consistent = !missing_track &&
            validateTrackHeadingConsistency(state.track, state.heading,
                                            state.ground_speed, state.airspeed);
        if (!result.ground_track_heading_consistent) {
            result.failures.push_back(ValidationFailureType::CONSISTENCY_FAILED);
            result.failure_descriptions.push_back(missing_track
                ? "Ground track unavailable for heading consistency check"
                : "Ground track and heading inconsistent beyond wind effects");
        }
    }

    // Energy balance validation
    if (compare_to_history && state.airspeed > 80.0) {
        result.energy_balance_valid = validateEnergyBalance(
            state.airspeed,
            state.altitude,
            state.vertical_speed,
            previous_state.airspeed,
            previous_state.altitude,
            dt_seconds);
        if (!result.energy_balance_valid) {
            result.failures.push_back(ValidationFailureType::PHYSICS_VIOLATION);
            result.failure_descriptions.push_back(
                "Energy balance violation detected");
        }
    }

    // =========================================================================
    // Calculate Overall Validation Status
    // =========================================================================

    // Determine overall validity
    result.all_valid = result.failures.empty();
    result.critical_valid = result.airspeed_validation.valid &&
                           result.altitude_validation.valid &&
                           result.attitude_pitch_validation.valid &&
                           result.attitude_roll_validation.valid &&
                           result.angle_of_attack_validation.valid &&
                           !critical_sensor_status_invalid;

    // Calculate overall confidence based on individual parameter confidences
    double total_confidence = 0.0;
    int param_count = 0;

    auto addConfidence = [&](const ParameterValidationResult& pvr) {
        total_confidence += pvr.confidence;
        param_count++;
    };

    addConfidence(result.airspeed_validation);
    addConfidence(result.altitude_validation);
    addConfidence(result.attitude_pitch_validation);
    addConfidence(result.attitude_roll_validation);
    addConfidence(result.attitude_yaw_validation);
    addConfidence(result.angle_of_attack_validation);

    if (param_count > 0) {
        result.overall_confidence = total_confidence / param_count;
    }

    // Reduce confidence for cross-check failures
    if (!result.airspeed_altitude_consistent) result.overall_confidence *= 0.9;
    if (!result.attitude_rate_consistent) result.overall_confidence *= 0.9;
    if (!result.vertical_speed_pitch_consistent) result.overall_confidence *= 0.95;
    if (!result.energy_balance_valid) result.overall_confidence *= 0.9;

    // =========================================================================
    // Timing Compliance Check per SR-FCC-03
    // =========================================================================

    auto validation_end = std::chrono::steady_clock::now();
    result.validation_latency_ms = std::chrono::duration<double, std::milli>(
        validation_end - validation_start).count();

    result.timing_compliant = result.validation_latency_ms <= config_.max_validation_time_ms;

    if (!result.timing_compliant) {
        // Log timing violation but do not invalidate results
        // The validation result is still useful even if timing exceeded
    }

    // =========================================================================
    // Update State History and Statistics
    // =========================================================================

    if (!fresh_at_receipt || !ordered ||
        !isSampleCurrentUnlocked(state, validation_end)) {
        result.all_valid = false;
        result.critical_valid = false;
        result.overall_confidence = 0.0;
        result.failures.push_back(ValidationFailureType::STALE_DATA);
        result.failure_descriptions.push_back(ordered
            ? "Aircraft measurement is outside the sensor age limit"
            : "Published measurement time did not advance");
    } else if (!published || result.all_valid) {
        // A rejected publication must not become the next rate reference.
        if (!same_clock) state_history_.clear();
        updateStateHistory(state);
    }
    updateStatistics(result);

    // Store last result
    last_result_ = result;

    // Handle consecutive failures for alerting per SR-FCC-04
    if (!result.all_valid) {
        consecutive_failures_++;
        if (consecutive_failures_ >= MAX_CONSECUTIVE_FAILURES_BEFORE_ALERT &&
            failure_callback_) {
            failure_callback_(result);
        }
    } else {
        consecutive_failures_ = 0;
    }

    return result;
}

bool AFDMSensorInputValidator::isStateValidForAutopilot(const AircraftState& state) {
    auto result = validateAircraftState(state);
    return result.critical_valid;
}

double AFDMSensorInputValidator::getSensorDataConfidence(const AircraftState& state) {
    auto result = validateAircraftState(state);
    return result.overall_confidence;
}

bool AFDMSensorInputValidator::isSampleCurrent(
    const AircraftState& state, TimePoint now) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return isSampleCurrentUnlocked(state, now);
}

bool AFDMSensorInputValidator::isSampleCurrentUnlocked(
    const AircraftState& state, TimePoint now) const {
    if (state.timestamp <= TimePoint{} || state.timestamp > now ||
        !AircraftStatePublisher::isFreshForControl(state, now)) {
        return false;
    }

    const auto sample_age = std::chrono::duration<double, std::milli>(
        now - state.timestamp).count();
    return sample_age <= config_.max_data_age_ms;
}

void AFDMSensorInputValidator::registerFailureCallback(ValidationFailureCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    failure_callback_ = callback;
}

const AFDMSensorInputValidator::ValidationConfig& AFDMSensorInputValidator::getConfig() const {
    return config_;
}

void AFDMSensorInputValidator::setConfig(const ValidationConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
}

AFDMSensorInputValidator::ValidationStatistics AFDMSensorInputValidator::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return statistics_;
}

void AFDMSensorInputValidator::resetStatistics() {
    std::lock_guard<std::mutex> lock(mutex_);
    statistics_ = ValidationStatistics{};
}

std::string AFDMSensorInputValidator::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(2);

    report << "================================================================\n";
    report << "AFDM Sensor Input Validation Compliance Report\n";
    report << "================================================================\n\n";

    report << "Requirement Compliance:\n";
    report << "  IR-AFDM-06 (Independent Sensor Validation): IMPLEMENTED\n";
    report << "  SR-FCC-03 (100ms Detection): " << statistics_.sr_fcc_03_compliance_rate << "% compliant\n";
    report << "  SR-FCC-04 (Alert on Discrepancy): IMPLEMENTED via callback\n";
    report << "  DR-SIF-01 (Range/Rate/Cross-check): IMPLEMENTED\n\n";

    report << "Validation Statistics:\n";
    report << "  Total validations: " << statistics_.total_validations << "\n";
    report << "  Successful: " << statistics_.successful_validations << "\n";
    report << "  Failed: " << statistics_.failed_validations << "\n";
    report << "  Timing violations: " << statistics_.timing_violations << "\n\n";

    report << "Failure Breakdown:\n";
    report << "  Range failures: " << statistics_.range_failures << "\n";
    report << "  Rate failures: " << statistics_.rate_failures << "\n";
    report << "  Consistency failures: " << statistics_.consistency_failures << "\n";
    report << "  Frozen data: " << statistics_.frozen_failures << "\n";
    report << "  Physics violations: " << statistics_.physics_failures << "\n";
    report << "  Sensor status failures: " << statistics_.sensor_status_failures << "\n\n";

    report << "Timing Metrics:\n";
    report << "  Average validation time: " << statistics_.average_validation_time_ms << " ms\n";
    report << "  Maximum validation time: " << statistics_.max_validation_time_ms << " ms\n";
    report << "  Minimum validation time: " << statistics_.min_validation_time_ms << " ms\n";

    return report.str();
}

AFDMSensorInputValidator::ValidationResult AFDMSensorInputValidator::getLastValidationResult() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_result_;
}

bool AFDMSensorInputValidator::isValidationHealthy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return consecutive_failures_ < MAX_CONSECUTIVE_FAILURES_BEFORE_ALERT;
}

// Private helper methods

AFDMSensorInputValidator::ParameterValidationResult
AFDMSensorInputValidator::validateRange(
    const std::string& param_name,
    double value,
    double min_value,
    double max_value) {

    ParameterValidationResult result;
    result.value = value;
    result.validation_time = std::chrono::steady_clock::now();

    // Check for NaN or infinity
    if (std::isnan(value) || std::isinf(value)) {
        result.valid = false;
        result.confidence = 0.0;
        result.failure_reason = param_name + " is NaN or infinity";
        return result;
    }

    // Range check
    if (value < min_value || value > max_value) {
        result.valid = false;
        result.confidence = 0.0;
        result.failure_reason = param_name + " = " + std::to_string(value) +
                               " outside range [" + std::to_string(min_value) +
                               ", " + std::to_string(max_value) + "]";
        return result;
    }

    // Calculate confidence based on proximity to limits
    double range = max_value - min_value;
    double center = (max_value + min_value) / 2.0;
    double distance_from_center = std::abs(value - center);
    double normalized_distance = distance_from_center / (range / 2.0);

    // Higher confidence near center, lower near edges
    result.confidence = 1.0 - (normalized_distance * 0.3);
    result.confidence = std::max(0.7, std::min(1.0, result.confidence));

    result.valid = true;
    return result;
}

AFDMSensorInputValidator::ParameterValidationResult
AFDMSensorInputValidator::validateRateOfChange(
    const std::string& param_name,
    double current_value,
    double previous_value,
    double dt_seconds,
    double max_rate) {

    ParameterValidationResult result;
    result.value = current_value;
    result.validation_time = std::chrono::steady_clock::now();

    if (dt_seconds < EPSILON) {
        result.valid = true;
        result.confidence = 1.0;
        return result;
    }

    double rate = (current_value - previous_value) / dt_seconds;

    if (std::abs(rate) > max_rate) {
        result.valid = false;
        result.confidence = 0.5;
        result.failure_reason = param_name + " rate = " + std::to_string(rate) +
                               " exceeds max " + std::to_string(max_rate);
        return result;
    }

    // Calculate confidence based on rate magnitude relative to limit
    double rate_ratio = std::abs(rate) / max_rate;
    result.confidence = 1.0 - (rate_ratio * 0.3);
    result.confidence = std::max(0.7, std::min(1.0, result.confidence));

    result.valid = true;
    return result;
}

bool AFDMSensorInputValidator::checkForFrozenData(
    const std::string& param_name,
    double current_value,
    double previous_value,
    double dt_seconds) {

    // Check if value has been constant for too long
    if (state_history_.size() < 10) {
        return false;  // Not enough history
    }

    double frozen_duration = 0.0;
    double last_value = current_value;

    for (auto it = state_history_.rbegin(); it != state_history_.rend(); ++it) {
        double hist_value = 0.0;
        if (param_name == "airspeed") hist_value = it->state.airspeed;
        else if (param_name == "altitude") hist_value = it->state.altitude;
        else return false;

        if (std::abs(hist_value - last_value) > 0.01) {
            break;  // Value changed
        }

        if (it != state_history_.rbegin()) {
            auto prev_it = std::prev(it);
            auto time_diff = prev_it->timestamp - it->timestamp;
            frozen_duration += std::chrono::duration<double>(time_diff).count();
        }

        if (frozen_duration > config_.frozen_threshold_s) {
            return true;  // Data is frozen
        }
    }

    return false;
}

bool AFDMSensorInputValidator::validateAirspeedAltitudeConsistency(
    double airspeed_kts,
    double altitude_ft,
    double temperature_c) {

    // At high altitude, indicated airspeed should be lower than at sea level
    // for the same true airspeed. Check for gross inconsistencies.

    if (altitude_ft < 0.0 || airspeed_kts < 0.0) {
        return true;  // Cannot validate with invalid inputs
    }

    // Standard atmosphere: temperature decreases with altitude
    double expected_temp_c = 15.0 + (altitude_ft * STANDARD_LAPSE_RATE_C_PER_FT);

    // Check temperature is within reasonable bounds of standard atmosphere
    double temp_deviation = std::abs(temperature_c - expected_temp_c);
    bool temp_reasonable = temp_deviation < 40.0;  // Allow for ISA +/- 40C

    // Check airspeed is physically possible at altitude
    // At very high altitude (>40000 ft), IAS should typically be below 300 kts
    if (altitude_ft > 40000.0 && airspeed_kts > 400.0) {
        return false;
    }

    // At very low altitude with very high airspeed, check for VMO violations
    // This is a reasonableness check, not a hard limit
    if (altitude_ft < 10000.0 && airspeed_kts > 450.0) {
        return false;
    }

    return temp_reasonable;
}

bool AFDMSensorInputValidator::validateAttitudeRateConsistency(
    const Attitude& attitude,
    double pitch_rate,
    double roll_rate,
    double yaw_rate,
    double dt_seconds) {

    if (state_history_.empty() || dt_seconds < EPSILON) {
        return true;
    }

    const auto& prev_attitude = state_history_.back().state.attitude;

    // Integrate rates to get expected attitude change
    double expected_pitch_change = pitch_rate * dt_seconds;
    double expected_roll_change = roll_rate * dt_seconds;

    // Actual attitude change
    double actual_pitch_change = attitude.pitch - prev_attitude.pitch;
    double actual_roll_change = attitude.roll - prev_attitude.roll;

    // Check consistency with tolerance
    double pitch_error = std::abs(actual_pitch_change - expected_pitch_change);
    double roll_error = std::abs(actual_roll_change - expected_roll_change);

    double max_pitch_error = std::abs(pitch_rate) * dt_seconds * config_.attitude_rate_tolerance +
                            config_.max_pitch_rate_deg_per_s * dt_seconds * 0.1;
    double max_roll_error = std::abs(roll_rate) * dt_seconds * config_.attitude_rate_tolerance +
                           config_.max_roll_rate_deg_per_s * dt_seconds * 0.1;

    return (pitch_error <= max_pitch_error) && (roll_error <= max_roll_error);
}

bool AFDMSensorInputValidator::validateVerticalSpeedPitchConsistency(
    double vertical_speed_fpm,
    double pitch_deg,
    double airspeed_kts) {

    // Vertical speed should be approximately: VS = V * sin(pitch) for small angles
    // This is a simplified check; actual VS depends on flight path angle, not pitch

    double airspeed_fpm = airspeed_kts * KNOTS_TO_FPS * 60.0;
    double pitch_rad = pitch_deg * M_PI / 180.0;

    // Expected VS based on pitch (simplified, ignoring AoA)
    double expected_vs = airspeed_fpm * std::sin(pitch_rad);

    // Allow significant tolerance because actual VS depends on many factors
    double tolerance = airspeed_fpm * config_.vs_pitch_tolerance + 1000.0;

    return std::abs(vertical_speed_fpm - expected_vs) <= tolerance;
}

bool AFDMSensorInputValidator::validateTrackHeadingConsistency(
    double track_deg,
    double heading_deg,
    double ground_speed_kts,
    double airspeed_kts) {

    // Difference between track and heading is due to wind
    double track_heading_diff = normalizeAngleDiff(track_deg - heading_deg);

    // Maximum difference depends on wind speed ratio
    // With strong headwind, track can be significantly different from heading
    double speed_ratio = ground_speed_kts / (airspeed_kts + EPSILON);

    // If groundspeed is much less than airspeed, we have headwind component
    // If groundspeed is much more than airspeed, we have tailwind component
    // Either way, drift angle should be limited

    // Maximum drift angle from wind: sin(drift) = crosswind / TAS
    // With max crosswind equal to airspeed, drift could be 90 degrees
    // But realistic drift is typically < 30 degrees

    double max_reasonable_drift = config_.track_heading_tolerance_deg;

    // Allow more drift at low speeds
    if (airspeed_kts < 100.0) {
        max_reasonable_drift *= 1.5;
    }

    return track_heading_diff <= max_reasonable_drift;
}

bool AFDMSensorInputValidator::validateEnergyBalance(
    double airspeed_kts,
    double altitude_ft,
    double vertical_speed_fpm,
    double previous_airspeed_kts,
    double previous_altitude_ft,
    double dt_seconds) {

    if (dt_seconds < EPSILON) {
        return true;
    }

    // Specific energy = V^2 / (2g) + h
    // Where V is true airspeed in ft/s and h is altitude in ft

    double g = 32.174;  // ft/s^2

    // Convert to ft/s
    double V_current = airspeed_kts * KNOTS_TO_FPS;
    double V_previous = previous_airspeed_kts * KNOTS_TO_FPS;

    // Current specific energy (approximate)
    double E_current = (V_current * V_current) / (2 * g) + altitude_ft;
    double E_previous = (V_previous * V_previous) / (2 * g) + previous_altitude_ft;

    // Energy rate
    double E_rate = (E_current - E_previous) / dt_seconds;

    // Expected energy rate from vertical speed and acceleration
    double V_dot = (V_current - V_previous) / dt_seconds;
    double expected_E_rate = (vertical_speed_fpm * FPM_TO_FPS) + (V_current * V_dot / g);

    // Allow tolerance for thrust and drag variations
    double tolerance = std::abs(expected_E_rate) * config_.energy_balance_tolerance + 50.0;

    return std::abs(E_rate - expected_E_rate) <= tolerance;
}

void AFDMSensorInputValidator::updateStateHistory(const AircraftState& state) {
    StateHistoryEntry entry;
    entry.state = state;
    entry.timestamp = state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE
        ? state.timestamp : std::chrono::steady_clock::now();

    state_history_.push_back(entry);

    // Limit history size
    while (state_history_.size() > config_.history_size) {
        state_history_.pop_front();
    }
}

void AFDMSensorInputValidator::updateStatistics(const ValidationResult& result) {
    statistics_.total_validations++;

    if (result.all_valid) {
        statistics_.successful_validations++;
    } else {
        statistics_.failed_validations++;

        // Count failure types
        for (const auto& failure : result.failures) {
            switch (failure) {
                case ValidationFailureType::RANGE_EXCEEDED:
                    statistics_.range_failures++;
                    break;
                case ValidationFailureType::RATE_EXCEEDED:
                    statistics_.rate_failures++;
                    break;
                case ValidationFailureType::CONSISTENCY_FAILED:
                    statistics_.consistency_failures++;
                    break;
                case ValidationFailureType::DATA_FROZEN:
                    statistics_.frozen_failures++;
                    break;
                case ValidationFailureType::PHYSICS_VIOLATION:
                    statistics_.physics_failures++;
                    break;
                case ValidationFailureType::SENSOR_STATUS_INVALID:
                    statistics_.sensor_status_failures++;
                    break;
                default:
                    break;
            }
        }
    }

    if (!result.timing_compliant) {
        statistics_.timing_violations++;
    }

    // Update timing metrics
    double n = static_cast<double>(statistics_.total_validations);
    statistics_.average_validation_time_ms =
        ((n - 1) * statistics_.average_validation_time_ms + result.validation_latency_ms) / n;
    statistics_.max_validation_time_ms =
        std::max(statistics_.max_validation_time_ms, result.validation_latency_ms);
    statistics_.min_validation_time_ms =
        std::min(statistics_.min_validation_time_ms, result.validation_latency_ms);

    // Update SR-FCC-03 compliance rate
    statistics_.sr_fcc_03_compliance_rate =
        100.0 * (1.0 - static_cast<double>(statistics_.timing_violations) /
                      static_cast<double>(statistics_.total_validations));
}

std::string AFDMSensorInputValidator::failureTypeToString(ValidationFailureType type) const {
    switch (type) {
        case ValidationFailureType::NONE:
            return "NONE";
        case ValidationFailureType::RANGE_EXCEEDED:
            return "RANGE_EXCEEDED";
        case ValidationFailureType::RATE_EXCEEDED:
            return "RATE_EXCEEDED";
        case ValidationFailureType::CONSISTENCY_FAILED:
            return "CONSISTENCY_FAILED";
        case ValidationFailureType::DATA_FROZEN:
            return "DATA_FROZEN";
        case ValidationFailureType::DATA_DISCONTINUITY:
            return "DATA_DISCONTINUITY";
        case ValidationFailureType::STALE_DATA:
            return "STALE_DATA";
        case ValidationFailureType::PHYSICS_VIOLATION:
            return "PHYSICS_VIOLATION";
        case ValidationFailureType::SENSOR_STATUS_INVALID:
            return "SENSOR_STATUS_INVALID";
        default:
            return "UNKNOWN";
    }
}

} // namespace ap
