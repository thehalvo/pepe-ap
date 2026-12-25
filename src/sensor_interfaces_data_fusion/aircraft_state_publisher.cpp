#include "aircraft_state_publisher.h"
#include "circular_angle_math.h"
#include "fault_detector.h"
#include "fep_redundant_monitoring_channels.h"
#include "sensor_accuracy_validation.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace ap {

TimePoint AircraftStatePublisher::oldestContributingSample(
    const SensorData& sample) noexcept {
    const auto oldest = sample.state.oldest_contributing_sample;
    return oldest == TimePoint{} ? sample.timestamp : oldest;
}

bool AircraftStatePublisher::isFreshSensorSample(
    const SensorData& sample,
    TimePoint now) noexcept {
    const TimePoint oldest = oldestContributingSample(sample);
    return sample.timestamp != TimePoint{} && oldest != TimePoint{} &&
           oldest <= sample.timestamp && sample.timestamp <= now &&
           oldest > now - maximum_control_state_age;
}

StatusCode AircraftStatePublisher::publish(
    const AircraftState& state,
    const SensorFusionMetadata& metadata) {
    if (!isValidPublication(state, metadata)) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    AircraftStatePublication candidate{state, metadata, 0, {}};
    std::lock_guard<std::mutex> lock(mutex_);
    if (latest_publication_ &&
        state.timestamp < latest_publication_->state.timestamp) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    if (next_sequence_number_ == std::numeric_limits<uint64_t>::max()) {
        return StatusCode::ERROR_GENERAL;
    }

    candidate.published_at = std::chrono::steady_clock::now();
    if (!isFreshForControl(state, candidate.published_at)) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    candidate.sequence_number = next_sequence_number_++;
    latest_publication_ = std::move(candidate);
    return StatusCode::OK;
}

std::optional<AircraftStatePublication>
AircraftStatePublisher::getLatestPublication() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_publication_;
}

bool AircraftStatePublisher::hasPublication() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_publication_.has_value();
}

bool AircraftStatePublisher::isFresh(
    std::chrono::steady_clock::duration maximum_age,
    TimePoint now) const {
    if (maximum_age < std::chrono::steady_clock::duration::zero()) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!latest_publication_ || now < latest_publication_->state.timestamp) {
        return false;
    }

    const auto& state = latest_publication_->state;
    return now - state.oldest_contributing_sample < maximum_age;
}

void AircraftStatePublisher::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_publication_.reset();
    next_sequence_number_ = 1;
}

namespace {
bool finiteAircraftState(const AircraftState& state) {
    const auto state_values = {
        state.attitude.pitch,
        state.attitude.roll,
        state.attitude.yaw,
        state.pitch_rate,
        state.roll_rate,
        state.yaw_rate,
        state.nx,
        state.ny,
        state.nz,
        state.airspeed,
        state.altitude,
        state.angle_of_attack,
        state.aoa_rate_deg_per_sec,
        state.sideslip_angle,
        state.position_x,
        state.position_y,
        state.position_z,
        state.velocity_x,
        state.velocity_y,
        state.velocity_z,
        state.radar_altitude,
        state.vertical_speed,
        state.ground_speed,
        state.track,
        state.heading,
        state.airspeed_reference,
        state.position.latitude,
        state.position.longitude,
        state.position.altitude,
        state.flap_position_deg,
        state.slat_position_deg,
        state.weight_kg,
        state.weight_lbs,
        state.center_of_gravity_pct,
        state.cg_mac,
        state.mach_number,
        state.thrust_setting_pct,
        state.temperature_c,
        state.bank_angle,
        state.load_factor_g,
        state.vertical_acceleration,
        state.wind_crosswind_kt,
        state.gust_intensity,
        state.sensor_degradation,
        state.system_health,
        state.weight,
        state.cg_position,
        state.vref_landing,
        state.vstall_current,
        state.vfe_current,
        state.vle,
        state.vlo_extend,
        state.vlo_retract,
        state.vmo,
        state.radio_altitude,
        state.control_column_position,
        state.control_wheel_position};
    return std::all_of(
        state_values.begin(), state_values.end(),
        [](double value) { return std::isfinite(value); });
}
}

bool AircraftStatePublisher::hasValidCriticalSensors(const AircraftState& state) {
    const auto& status = state.sensor_status;
    return state.sensor_validity_flags != 0 && status.any_aoa_valid &&
           !status.all_aoa_invalid && status.any_airspeed_valid &&
           (status.aoa_primary_valid || status.aoa_secondary_valid ||
            status.aoa_tertiary_valid || status.aoa_computed_valid) &&
           (status.airspeed_primary_valid || status.airspeed_secondary_valid ||
            status.hasValidStandbyAirspeed());
}

bool AircraftStatePublisher::criticalMeasurementsAgree(
    const AircraftState& first, const AircraftState& second) {
    const auto aligned = [](double first_angle, double second_angle, double tolerance) {
        return std::isfinite(first_angle) && std::isfinite(second_angle) &&
               std::abs(circularDifferenceDegrees(first_angle, second_angle)) <= tolerance;
    };
    constexpr double attitude_limit = SensorAccuracyValidation::ATTITUDE_ACCURACY_TOLERANCE_DEGREES;
    constexpr double heading_limit = FaultDetector::SENSOR_TOLERANCE_ATTITUDE;
    return std::abs(first.airspeed - second.airspeed) <=
               FaultDetector::SENSOR_TOLERANCE_AIRSPEED &&
           std::abs(first.altitude - second.altitude) <=
               FaultDetector::SENSOR_TOLERANCE_ALTITUDE &&
           std::abs(first.angle_of_attack - second.angle_of_attack) <=
               RedundantMonitoringConfig{}.aoa_discrepancy_threshold_deg &&
           std::abs(first.attitude.pitch - second.attitude.pitch) <= attitude_limit &&
           aligned(first.attitude.roll, second.attitude.roll, attitude_limit) &&
           aligned(first.attitude.yaw, second.attitude.yaw, heading_limit) &&
           aligned(first.heading, second.heading, heading_limit);
}

StatusCode AircraftStatePublisher::validateControlSource(
    const SensorData& sample, const std::string& source_id, TimePoint now) {
    const auto& source = sample.fusion_metadata;
    if (source_id.empty() || source.source_id != source_id ||
        sample.origin != SensorDataOrigin::VALIDATED_SENSOR_SELECTION ||
        sample.state.origin != sample.origin || source.origin != sample.origin ||
        source.contributing_sources.size() != 1 || source.contributing_sources.front() != source_id ||
        std::find(source.rejected_sources.begin(), source.rejected_sources.end(), source_id) !=
            source.rejected_sources.end()) {
        return StatusCode::ERROR_INVALID_SOURCE;
    }
    if (sample.timestamp != sample.state.timestamp ||
        sample.timestamp != source.fusion_time ||
        !isFreshSensorSample(sample, now)) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    const auto valid_weight = [](double value) {
        return value > 0.0 && value <= 1.0;
    };
    if (!source.valid || !valid_weight(source.quality_factor) ||
        !valid_weight(source.confidence) || !valid_weight(sample.signalQuality) ||
        !std::isfinite(source.uncertainty) || source.uncertainty < 0.0) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    const auto& state = sample.state;
    if (!sample.airspeed_valid || !sample.altitude_valid || !sample.attitude_valid ||
        !sample.aoa_valid || !sample.rates_valid || !hasValidCriticalSensors(state) ||
        !finiteAircraftState(state)) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    if (sample.airspeed_knots != state.airspeed || sample.altitude_ft != state.altitude ||
        sample.aoa_deg != state.angle_of_attack || sample.attitude.pitch != state.attitude.pitch ||
        sample.attitude.roll != state.attitude.roll || sample.attitude.yaw != state.attitude.yaw) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    if (sample.gps_valid &&
        (!std::isfinite(sample.gps_latitude_deg) || !std::isfinite(sample.gps_longitude_deg))) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    return StatusCode::OK;
}

bool AircraftStatePublisher::isValidPublication(
    const AircraftState& state,
    const SensorFusionMetadata& metadata) {
    const bool valid_source_quality = std::all_of(
        metadata.source_quality.begin(), metadata.source_quality.end(),
        [](const SensorSourceQuality& source) {
            return std::isfinite(source.quality_factor) &&
                   source.quality_factor >= 0.0 &&
                   source.quality_factor <= 1.0;
        });
    const bool valid_metadata =
        metadata.valid &&
        metadata.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
        metadata.fusion_time != TimePoint() &&
        std::isfinite(metadata.quality_factor) &&
        metadata.quality_factor >= 0.0 && metadata.quality_factor <= 1.0 &&
        std::isfinite(metadata.confidence) &&
        metadata.confidence >= 0.0 && metadata.confidence <= 1.0 &&
        std::isfinite(metadata.uncertainty) && metadata.uncertainty >= 0.0 &&
        valid_source_quality;

    return finiteAircraftState(state) && state.timestamp != TimePoint() &&
           state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
           state.oldest_contributing_sample != TimePoint() &&
           state.oldest_contributing_sample <= state.timestamp &&
           valid_metadata;
}

}
