#include "aircraft_state_publisher.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace ap {

StatusCode AircraftStatePublisher::publish(
    const AircraftState& state,
    const SensorFusionMetadata& metadata) {
    if (!isValidPublication(state, metadata)) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    const TimePoint published_at = std::chrono::steady_clock::now();

    std::lock_guard<std::mutex> lock(mutex_);
    if (latest_publication_ &&
        state.timestamp < latest_publication_->state.timestamp) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    if (next_sequence_number_ == std::numeric_limits<uint64_t>::max()) {
        return StatusCode::ERROR_GENERAL;
    }

    latest_publication_ = AircraftStatePublication{
        state, metadata, next_sequence_number_++, published_at};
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

    return now - latest_publication_->state.timestamp <= maximum_age;
}

void AircraftStatePublisher::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_publication_.reset();
    next_sequence_number_ = 1;
}

bool AircraftStatePublisher::isValidPublication(
    const AircraftState& state,
    const SensorFusionMetadata& metadata) {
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
    const bool finite_state = std::all_of(
        state_values.begin(), state_values.end(),
        [](double value) { return std::isfinite(value); });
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

    return finite_state && state.timestamp != TimePoint() &&
           state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
           valid_metadata;
}

}
