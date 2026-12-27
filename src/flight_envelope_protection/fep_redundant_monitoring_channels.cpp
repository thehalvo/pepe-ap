#include "fep_redundant_monitoring_channels.h"
#include "logger.h"
#include "sensor_disagreement_limits.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ap {

// ============================================================================
// FEPMonitoringChannel Implementation
// ============================================================================

FEPMonitoringChannel::FEPMonitoringChannel(
    int channel_id, const AircraftConfiguration& config,
    std::chrono::milliseconds max_measurement_age)
    : channel_id_(channel_id), config_(config),
      max_measurement_age_(max_measurement_age),
      source_sensor_id_("channel_" + std::to_string(channel_id)) {
    health_.status = MonitoringChannelStatus::STANDBY;
    health_.health_percentage = 100.0;
    health_.accuracy_factor = 1.0;
    health_.consecutive_failures = 0;
    health_.total_failures = 0;
    health_.self_test_passed = false;
    last_update_time_ = std::chrono::steady_clock::now();

    // Initialize measurements with invalid state
    for (auto type : {EnvelopeParameterType::AIRSPEED, EnvelopeParameterType::AOA,
                     EnvelopeParameterType::BANK_ANGLE, EnvelopeParameterType::PITCH_ANGLE,
                     EnvelopeParameterType::LOAD_FACTOR}) {
        ChannelMeasurement m;
        m.parameter_type = type;
        m.channel_id = channel_id_;
        m.value = 0.0;
        m.uncertainty = 0.0;
        m.valid = false;
        m.timestamp = std::chrono::steady_clock::time_point{};
        m.quality_factor = 0.0;
        m.source_sensor_id = source_sensor_id_;
        measurements_[type] = m;
    }
}

StatusCode FEPMonitoringChannel::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Run initial self-test
    StatusCode test_result = runSelfTest();
    if (test_result != StatusCode::OK) {
        health_.status = MonitoringChannelStatus::FAILED;
        health_.self_test_passed = false;
        health_.failure_reason = "Initial self-test failed";
        return test_result;
    }

    health_.status = MonitoringChannelStatus::ACTIVE;
    health_.self_test_passed = true;
    health_.health_percentage = 100.0;
    health_.last_valid_reading = std::chrono::steady_clock::now();

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "FEP Monitoring Channel " + std::to_string(channel_id_) + " initialized successfully");

    return StatusCode::OK;
}

StatusCode FEPMonitoringChannel::update(const AircraftState& state) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (health_.status == MonitoringChannelStatus::FAILED) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }

    const auto now = std::chrono::steady_clock::now();
    const auto sampled_at = state.oldest_contributing_sample == TimePoint{}
        ? state.timestamp : state.oldest_contributing_sample;
    if (sampled_at == TimePoint{} || sampled_at > state.timestamp ||
        state.timestamp > now || now - sampled_at >= max_measurement_age_) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    bool any_valid_measurement = false;
    const auto update = [this, sampled_at, &any_valid_measurement](
                            EnvelopeParameterType type, double value,
                            double uncertainty, bool source_valid = true) {
        auto& current = measurements_.at(type);
        if (sampled_at < current.timestamp) return;
        if (sampled_at == current.timestamp && source_valid && current.value == value) return;
        const bool valid = updateMeasurementLocked(
            type, value, sampled_at, source_valid, uncertainty, source_sensor_id_, false);
        any_valid_measurement = any_valid_measurement || valid;
    };

    update(EnvelopeParameterType::AIRSPEED, state.airspeed,
           calculateUncertainty(EnvelopeParameterType::AIRSPEED, state),
           state.sensor_status.any_airspeed_valid);
    update(EnvelopeParameterType::AOA, state.angle_of_attack,
           calculateUncertainty(EnvelopeParameterType::AOA, state),
           state.sensor_status.any_aoa_valid && !state.sensor_status.all_aoa_invalid);
    update(EnvelopeParameterType::BANK_ANGLE, state.attitude.roll,
           calculateUncertainty(EnvelopeParameterType::BANK_ANGLE, state));
    update(EnvelopeParameterType::PITCH_ANGLE, state.attitude.pitch,
           calculateUncertainty(EnvelopeParameterType::PITCH_ANGLE, state));
    update(EnvelopeParameterType::LOAD_FACTOR, state.normalLoadFactorG(), 0.1);

    if (any_valid_measurement) {
        last_update_time_ = sampled_at;
        health_.consecutive_failures = 0;
        health_.last_valid_reading = sampled_at;

        // Gradually recover health
        if (health_.status == MonitoringChannelStatus::DEGRADED) {
            health_.health_percentage = std::min(100.0, health_.health_percentage + 1.0);
            if (health_.health_percentage >= 90.0) {
                health_.status = MonitoringChannelStatus::ACTIVE;
            }
        }
    }

    return StatusCode::OK;
}

StatusCode FEPMonitoringChannel::updateMeasurement(
    EnvelopeParameterType type, double value,
    std::chrono::steady_clock::time_point timestamp,
    const std::string& source_sensor_id, bool source_valid) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (health_.status == MonitoringChannelStatus::FAILED) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    if (source_sensor_id.empty() || source_sensor_id != source_sensor_id_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    const auto now = std::chrono::steady_clock::now();
    if (timestamp == std::chrono::steady_clock::time_point{} || timestamp > now ||
        now - timestamp >= max_measurement_age_) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }

    const auto current = measurements_.find(type);
    if (current == measurements_.end() || timestamp <= current->second.timestamp) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }

    double base_uncertainty = 0.1;
    switch (type) {
        case EnvelopeParameterType::AIRSPEED: base_uncertainty = 2.0; break;
        case EnvelopeParameterType::AOA: base_uncertainty = 0.5; break;
        case EnvelopeParameterType::BANK_ANGLE: base_uncertainty = 0.3; break;
        case EnvelopeParameterType::PITCH_ANGLE: base_uncertainty = 0.3; break;
        case EnvelopeParameterType::LOAD_FACTOR: base_uncertainty = 0.1; break;
    }
    const bool valid = updateMeasurementLocked(
        type, value, timestamp, source_valid, base_uncertainty, source_sensor_id, true);
    if (valid) {
        health_.last_valid_reading = timestamp;
        if (health_.status == MonitoringChannelStatus::DEGRADED) {
            health_.health_percentage = std::min(100.0, health_.health_percentage + 1.0);
            if (health_.health_percentage >= 90.0) {
                health_.status = MonitoringChannelStatus::ACTIVE;
            }
        }
    }
    last_update_time_ = timestamp;
    return StatusCode::OK;
}

StatusCode FEPMonitoringChannel::invalidateMeasurement(
    EnvelopeParameterType type,
    std::chrono::steady_clock::time_point timestamp,
    const std::string& source_sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (source_sensor_id.empty() || source_sensor_id != source_sensor_id_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    const auto now = std::chrono::steady_clock::now();
    if (timestamp == std::chrono::steady_clock::time_point{} || timestamp > now) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    const auto current = measurements_.find(type);
    if (current == measurements_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (timestamp < current->second.timestamp) {
        return StatusCode::OK;
    }

    current->second.valid = false;
    current->second.timestamp = timestamp;
    current->second.quality_factor = 0.0;
    current->second.source_sensor_id = source_sensor_id;
    previous_values_.erase(type);
    previous_timestamps_.erase(type);
    return StatusCode::OK;
}

StatusCode FEPMonitoringChannel::bindSourceIdentity(
    const std::string& source_sensor_id) {
    if (source_sensor_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& [type, measurement] : measurements_) {
        (void)type;
        if (measurement.timestamp != std::chrono::steady_clock::time_point{}) {
            return StatusCode::ERROR_INVALID_STATE;
        }
    }
    source_sensor_id_ = source_sensor_id;
    for (auto& [type, measurement] : measurements_) {
        (void)type;
        measurement.source_sensor_id = source_sensor_id_;
    }
    return StatusCode::OK;
}

ChannelMeasurement FEPMonitoringChannel::getMeasurement(EnvelopeParameterType type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = measurements_.find(type);
    if (it != measurements_.end()) {
        return it->second;
    }

    // Return invalid measurement if type not found
    ChannelMeasurement invalid;
    invalid.parameter_type = type;
    invalid.channel_id = channel_id_;
    invalid.valid = false;
    return invalid;
}

bool FEPMonitoringChannel::tryGetMeasurement(
    EnvelopeParameterType type, ChannelMeasurement& measurement) const {
    measurement.channel_id = channel_id_;
    measurement.parameter_type = type;
    measurement.valid = false;
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock() || health_.status == MonitoringChannelStatus::FAILED) {
        return false;
    }
    const auto found = measurements_.find(type);
    if (found == measurements_.end()) {
        measurement = ChannelMeasurement{};
        measurement.parameter_type = type;
        measurement.channel_id = channel_id_;
        measurement.source_sensor_id = source_sensor_id_;
        return true;
    }
    measurement = found->second;
    return true;
}

bool FEPMonitoringChannel::updateMeasurementLocked(
    EnvelopeParameterType type, double value,
    std::chrono::steady_clock::time_point timestamp, bool source_valid,
    double uncertainty, const std::string& source_sensor_id, bool monitoring_only) {
    const auto found = measurements_.find(type);
    if (found == measurements_.end()) {
        return false;
    }

    const bool valid = source_valid && validateMeasurement(type, value, timestamp);
    ChannelMeasurement& measurement = found->second;
    measurement.parameter_type = type;
    measurement.channel_id = channel_id_;
    measurement.value = value;
    measurement.valid = valid;
    measurement.timestamp = timestamp;
    measurement.uncertainty = uncertainty;
    measurement.monitoring_only = monitoring_only;
    double quality_divisor = 5.0;
    if (type == EnvelopeParameterType::AIRSPEED) quality_divisor = 10.0;
    if (type == EnvelopeParameterType::LOAD_FACTOR ||
        type == EnvelopeParameterType::PITCH_ANGLE) quality_divisor = 2.0;
    measurement.quality_factor = valid
        ? std::clamp(1.0 - uncertainty / quality_divisor, 0.0, 1.0)
        : 0.0;
    measurement.source_sensor_id = source_sensor_id;

    if (valid) {
        previous_values_[type] = value;
        previous_timestamps_[type] = timestamp;
    }
    return valid;
}

std::vector<ChannelMeasurement> FEPMonitoringChannel::getAllMeasurements() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<ChannelMeasurement> result;
    result.reserve(measurements_.size());
    for (const auto& [type, measurement] : measurements_) {
        result.push_back(measurement);
    }
    return result;
}

MonitoringChannelHealth FEPMonitoringChannel::getHealth() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return health_;
}

StatusCode FEPMonitoringChannel::runSelfTest() {
    // Self-test validates internal state and simulates a measurement cycle

    // Check that all measurement containers are initialized
    if (measurements_.size() < 3) {
        health_.self_test_passed = false;
        health_.failure_reason = "Measurement containers not initialized";
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Validate configuration bounds are reasonable
    if (config_.envelope_limits.max_speed_knots.hard_limit <= 0 ||
        config_.envelope_limits.max_aoa_deg.hard_limit <= 0) {
        health_.self_test_passed = false;
        health_.failure_reason = "Invalid configuration limits";
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    health_.self_test_passed = true;
    return StatusCode::OK;
}

void FEPMonitoringChannel::markFailed(const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    health_.status = MonitoringChannelStatus::FAILED;
    health_.failure_reason = reason;
    health_.last_failure_time = std::chrono::steady_clock::now();
    health_.health_percentage = 0.0;
    for (auto& entry : measurements_) {
        entry.second.valid = false;
        entry.second.quality_factor = 0.0;
    }
    previous_values_.clear();
    previous_timestamps_.clear();

    AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                "Channel " + std::to_string(channel_id_) + " marked as failed: " + reason);
}

StatusCode FEPMonitoringChannel::attemptRecovery() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (health_.status != MonitoringChannelStatus::FAILED) {
        return StatusCode::OK; // Not in failed state
    }

    // Run self-test to check if channel can recover
    StatusCode test_result = runSelfTest();
    if (test_result != StatusCode::OK) {
        return test_result;
    }

    // Reset to degraded state for monitoring
    health_.status = MonitoringChannelStatus::DEGRADED;
    health_.health_percentage = 50.0;
    health_.consecutive_failures = 0;
    health_.failure_reason.clear();

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "Channel " + std::to_string(channel_id_) + " recovery initiated, now in degraded mode");

    return StatusCode::OK;
}

bool FEPMonitoringChannel::isValid() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return health_.status == MonitoringChannelStatus::ACTIVE ||
           health_.status == MonitoringChannelStatus::DEGRADED;
}

bool FEPMonitoringChannel::validateMeasurement(
    EnvelopeParameterType type, double value,
    std::chrono::steady_clock::time_point timestamp) const {
    // Check for NaN or Inf
    if (!std::isfinite(value)) {
        return false;
    }

    // Range validation
    switch (type) {
        case EnvelopeParameterType::AIRSPEED:
            if (value < MIN_AIRSPEED_KTS || value > MAX_AIRSPEED_KTS) {
                return false;
            }
            break;

        case EnvelopeParameterType::AOA:
            if (value < MIN_AOA_DEG || value > MAX_AOA_DEG) {
                return false;
            }
            break;

        case EnvelopeParameterType::BANK_ANGLE:
            if (value < MIN_BANK_ANGLE_DEG || value > MAX_BANK_ANGLE_DEG) {
                return false;
            }
            break;

        case EnvelopeParameterType::PITCH_ANGLE:
            if (std::abs(value) > 90.0) return false;
            break;

        case EnvelopeParameterType::LOAD_FACTOR:
            if (!AircraftState::normalLoadInSensorRange(value)) return false;
            break;
    }

    // Rate-of-change validation
    auto prev_it = previous_values_.find(type);
    auto prev_time_it = previous_timestamps_.find(type);
    if (prev_it != previous_values_.end() && prev_time_it != previous_timestamps_.end()) {
        double dt = std::chrono::duration<double>(timestamp - prev_time_it->second).count();

        if (dt <= 0.0) {
            return false;
        }
        if (dt > 0.01) { // Avoid division by very small numbers
            double rate = std::abs(value - prev_it->second) / dt;

            double max_rate = 0.0;
            switch (type) {
                case EnvelopeParameterType::AIRSPEED:
                    max_rate = MAX_AIRSPEED_RATE;
                    break;
                case EnvelopeParameterType::AOA:
                    max_rate = MAX_AOA_RATE;
                    break;
                case EnvelopeParameterType::BANK_ANGLE:
                    max_rate = MAX_BANK_RATE;
                    break;
                default:
                    max_rate = 1000.0; // No limit for other types
                    break;
            }

            if (rate > max_rate) {
                return false;
            }
        }
    }

    return true;
}

double FEPMonitoringChannel::calculateUncertainty(EnvelopeParameterType type,
                                                  const AircraftState& state) const {
    // Base uncertainty values
    double base_uncertainty = 0.0;
    switch (type) {
        case EnvelopeParameterType::AIRSPEED:
            base_uncertainty = 2.0; // +/- 2 kts base
            break;
        case EnvelopeParameterType::AOA:
            base_uncertainty = 0.5; // +/- 0.5 deg base
            break;
        case EnvelopeParameterType::BANK_ANGLE:
            base_uncertainty = 0.3; // +/- 0.3 deg base
            break;
        case EnvelopeParameterType::PITCH_ANGLE:
            base_uncertainty = 0.3;
            break;
        case EnvelopeParameterType::LOAD_FACTOR:
            base_uncertainty = 0.05;
            break;
    }

    // Increase uncertainty based on environmental conditions
    if (state.environmental_condition == EnvironmentalCondition::SEVERE_TURBULENCE) {
        base_uncertainty *= 2.0;
    } else if (state.environmental_condition == EnvironmentalCondition::MODERATE_TURBULENCE) {
        base_uncertainty *= 1.5;
    }

    // Increase uncertainty if channel health is degraded
    if (health_.status == MonitoringChannelStatus::DEGRADED) {
        base_uncertainty *= (1.0 + (100.0 - health_.health_percentage) / 100.0);
    }

    return base_uncertainty;
}

void FEPMonitoringChannel::updateHealth() {
    // Health is updated during measurement processing
    // This method can be used for periodic health assessment
}

// ============================================================================
// FEPRedundantMonitoringChannels Implementation
// ============================================================================

FEPRedundantMonitoringChannels::FEPRedundantMonitoringChannels(
    const AircraftConfiguration& config,
    const RedundantMonitoringConfig& monitoring_config)
    : aircraft_config_(config), monitoring_config_(monitoring_config) {

    // Validate configuration
    if (monitoring_config_.num_channels < 2 || monitoring_config_.num_channels > 3) {
        monitoring_config_.num_channels = 3; // Default to triplex
    }

    // Create monitoring channels
    for (int i = 0; i < monitoring_config_.num_channels; ++i) {
        channels_.push_back(std::make_unique<FEPMonitoringChannel>(
            i, config, monitoring_config_.max_channel_age));
    }

    // Initialize voting algorithms
    SensorVotingAlgorithms::VotingConfiguration voting_config;
    voting_config.threshold_percent = monitoring_config_.voting_threshold_percent;
    voting_config.min_confidence_required = monitoring_config_.min_confidence_required;
    voting_config.enable_adaptive_thresholds = true;
    voting_config.enable_fault_accommodation = true;
    voting_config.min_valid_sensors = monitoring_config_.min_channels_for_protection;

    voting_algorithms_ = std::make_unique<SensorVotingAlgorithms>();
    voting_algorithms_->initialize(voting_config);

    // Initialize statistics
    stats_ = RedundantMonitoringStats();
    for (int i = 0; i < monitoring_config_.num_channels; ++i) {
        stats_.channel_update_counts[i] = 0;
        stats_.channel_failure_counts[i] = 0;
        stats_.channel_availability_percent[i] = 100.0;
    }

    last_voting_time_ = std::chrono::steady_clock::now();
}

StatusCode FEPRedundantMonitoringChannels::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    StatusCode overall_status = StatusCode::OK;
    int successful_channels = 0;

    for (auto& channel : channels_) {
        StatusCode status = channel->initialize();
        if (status == StatusCode::OK) {
            successful_channels++;
        } else {
            overall_status = status;
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to initialize FEP monitoring channel " + std::to_string(channel->getChannelId()));
        }
    }

    // Check if minimum channels are available
    if (successful_channels < monitoring_config_.min_channels_for_protection) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Insufficient monitoring channels initialized: " + std::to_string(successful_channels)
                    + " of " + std::to_string(monitoring_config_.min_channels_for_protection) + " required");
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "FEP Redundant Monitoring Channels initialized: " + std::to_string(successful_channels)
               + " of " + std::to_string(monitoring_config_.num_channels) + " channels active"
               + " (SR FEP 04 compliance)");

    return overall_status;
}

StatusCode FEPRedundantMonitoringChannels::update(const std::vector<AircraftState>& states) {
    if (states.size() != static_cast<size_t>(monitoring_config_.num_channels)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    StatusCode overall_status = StatusCode::OK;
    for (int i = 0; i < monitoring_config_.num_channels; ++i) {
        const StatusCode status = updateChannel(i, states[i]);
        if (status != StatusCode::OK) {
            overall_status = status;
        }
    }

    return overall_status;
}

StatusCode FEPRedundantMonitoringChannels::updateChannel(int channel_id, const AircraftState& state) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= static_cast<int>(channels_.size())) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    const MonitoringChannelHealth previous_health =
        channels_[channel_id]->getHealth();
    const StatusCode status = channels_[channel_id]->update(state);
    const MonitoringChannelHealth current_health =
        channels_[channel_id]->getHealth();
    const bool newly_failed =
        previous_health.status != MonitoringChannelStatus::FAILED &&
        current_health.status == MonitoringChannelStatus::FAILED;

    // Update statistics
    {
        std::lock_guard<std::mutex> stats_lock(stats_mutex_);
        stats_.channel_update_counts[channel_id]++;

        if (newly_failed ||
            (status != StatusCode::OK &&
             previous_health.status != MonitoringChannelStatus::FAILED)) {
            stats_.channel_failure_counts[channel_id]++;
        }

        // Calculate availability percentage
        if (stats_.channel_update_counts[channel_id] > 0) {
            stats_.channel_availability_percent[channel_id] =
                100.0 * (1.0 - static_cast<double>(stats_.channel_failure_counts[channel_id]) /
                              static_cast<double>(stats_.channel_update_counts[channel_id]));
        }
    }

    // Check for channel failure and invoke callback
    if (newly_failed && channel_failure_callback_) {
        channel_failure_callback_(channel_id, current_health.failure_reason);
    }

    return status;
}

StatusCode FEPRedundantMonitoringChannels::bindChannelSourceIdentity(
    int channel_id, const std::string& source_sensor_id) {
    if (channel_id < 0 || channel_id >= static_cast<int>(channels_.size())) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    return channels_[channel_id]->bindSourceIdentity(source_sensor_id);
}

StatusCode FEPRedundantMonitoringChannels::updateChannelMeasurement(
    int channel_id, EnvelopeParameterType type, double value,
    std::chrono::steady_clock::time_point timestamp,
    const std::string& source_sensor_id, bool source_valid) {
    if (channel_id < 0 || channel_id >= static_cast<int>(channels_.size())) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Channel input uses only that channel's lock. It does not wait for voting,
    // the other channel, or FEP coordination.
    const StatusCode status = channels_[channel_id]->updateMeasurement(
        type, value, timestamp, source_sensor_id, source_valid);
    if (status == StatusCode::OK) {
        independent_channel_update_counts_[channel_id].fetch_add(1);
    }
    return status;
}

StatusCode FEPRedundantMonitoringChannels::invalidateChannelMeasurement(
    int channel_id, EnvelopeParameterType type,
    std::chrono::steady_clock::time_point timestamp,
    const std::string& source_sensor_id) {
    if (channel_id < 0 || channel_id >= static_cast<int>(channels_.size())) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    const StatusCode status = channels_[channel_id]->invalidateMeasurement(
        type, timestamp, source_sensor_id);
    if (status == StatusCode::OK) {
        independent_channel_update_counts_[channel_id].fetch_add(1);
    }
    return status;
}

std::vector<EnvelopeLimitObservation>
FEPRedundantMonitoringChannels::getEnvelopeLimitObservations() const {
    const auto now = std::chrono::steady_clock::now();
    std::vector<EnvelopeLimitObservation> observations;
    observations.reserve(channels_.size() * 5);

    constexpr std::array<EnvelopeParameterType, 5> parameter_types = {
        EnvelopeParameterType::AIRSPEED,
        EnvelopeParameterType::AOA,
        EnvelopeParameterType::BANK_ANGLE,
        EnvelopeParameterType::PITCH_ANGLE,
        EnvelopeParameterType::LOAD_FACTOR};

    for (const auto& channel : channels_) {
        for (const auto type : parameter_types) {
            ChannelMeasurement measurement{};
            measurement.channel_id = channel->getChannelId();
            measurement.parameter_type = type;
            const bool snapshot_available =
                channel->tryGetMeasurement(type, measurement);
            observations.push_back(makeLimitObservation(
                measurement, snapshot_available, now));
        }
    }

    for (std::size_t first = 0; first < observations.size(); ++first) {
        auto& first_observation = observations[first];
        if (!first_observation.snapshot_available ||
            !first_observation.measurement_valid ||
            first_observation.measurement_stale) {
            continue;
        }
        for (std::size_t second = first + 1; second < observations.size(); ++second) {
            auto& second_observation = observations[second];
            if (second_observation.parameter_type != first_observation.parameter_type ||
                second_observation.channel_id == first_observation.channel_id ||
                !second_observation.snapshot_available ||
                !second_observation.measurement_valid ||
                second_observation.measurement_stale) {
                continue;
            }
            if (std::abs(first_observation.value - second_observation.value) >
                getDiscrepancyThreshold(first_observation.parameter_type)) {
                first_observation.conflicting = true;
                second_observation.conflicting = true;
            }
        }
    }
    return observations;
}

std::vector<EnvelopeLimitAlert>
FEPRedundantMonitoringChannels::getCriticalEnvelopeAlerts() const {
    std::vector<EnvelopeLimitAlert> alerts;
    const auto observations = getEnvelopeLimitObservations();
    for (const auto& observation : observations) {
        if (!observation.snapshot_available || !observation.measurement_received ||
            !observation.measurement_valid || observation.measurement_stale ||
            !observation.hard_limit_exceeded) {
            continue;
        }

        bool lower_limit = observation.lower_limit_present &&
                           observation.value < observation.lower_hard_limit;
        if (observation.parameter_type == EnvelopeParameterType::BANK_ANGLE) {
            lower_limit = observation.value < 0.0;
        }
        alerts.push_back(EnvelopeLimitAlert{
            observation.channel_id, observation.source_sensor_id,
            observation.parameter_type, observation.value,
            observation.timestamp, lower_limit});
    }
    return alerts;
}

EnvelopeLimitObservation FEPRedundantMonitoringChannels::makeLimitObservation(
    const ChannelMeasurement& measurement, bool snapshot_available,
    std::chrono::steady_clock::time_point now) const {
    EnvelopeLimitObservation observation;
    observation.channel_id = measurement.channel_id;
    observation.source_sensor_id = measurement.source_sensor_id;
    observation.parameter_type = measurement.parameter_type;
    observation.value = measurement.value;
    observation.timestamp = measurement.timestamp;
    observation.snapshot_available = snapshot_available;
    observation.measurement_received =
        measurement.timestamp != std::chrono::steady_clock::time_point{};
    observation.measurement_valid = snapshot_available && measurement.valid &&
                                    std::isfinite(measurement.value);
    observation.measurement_stale = !observation.measurement_received ||
        measurement.timestamp > now ||
        now - measurement.timestamp >= monitoring_config_.max_channel_age;
    if (!snapshot_available) {
        observation.measurement_valid = false;
        observation.measurement_stale = true;
        return observation;
    }

    const auto& limits = aircraft_config_.envelope_limits;
    switch (measurement.parameter_type) {
        case EnvelopeParameterType::AIRSPEED:
            observation.lower_limit_present = true;
            observation.lower_soft_limit = limits.min_speed_knots.soft_limit;
            observation.lower_hard_limit = limits.min_speed_knots.hard_limit;
            observation.upper_limit_present = true;
            observation.upper_hard_limit = std::min(
                limits.max_speed_knots.hard_limit, limits.max_operating_speed);
            observation.upper_soft_limit = std::min(
                limits.max_speed_knots.soft_limit,
                observation.upper_hard_limit - limits.vmo_overspeed_margin_knots);
            break;
        case EnvelopeParameterType::AOA:
            observation.lower_limit_present = true;
            observation.lower_soft_limit = limits.min_aoa_deg.soft_limit;
            observation.lower_hard_limit = limits.min_aoa_deg.hard_limit;
            observation.upper_limit_present = true;
            observation.upper_soft_limit = limits.max_aoa_deg.soft_limit;
            observation.upper_hard_limit = limits.max_aoa_deg.hard_limit;
            break;
        case EnvelopeParameterType::BANK_ANGLE:
            observation.lower_limit_present = true;
            observation.lower_soft_limit = -limits.max_bank_angle_deg.soft_limit;
            observation.lower_hard_limit = -limits.max_bank_angle_deg.hard_limit;
            observation.upper_limit_present = true;
            observation.upper_soft_limit = limits.max_bank_angle_deg.soft_limit;
            observation.upper_hard_limit = limits.max_bank_angle_deg.hard_limit;
            break;
        case EnvelopeParameterType::PITCH_ANGLE:
            observation.lower_limit_present = true;
            observation.lower_soft_limit = -std::abs(limits.max_pitch_down_deg.soft_limit);
            observation.lower_hard_limit = -std::abs(limits.max_pitch_down_deg.hard_limit);
            observation.upper_limit_present = true;
            observation.upper_soft_limit = limits.max_pitch_up_deg.soft_limit;
            observation.upper_hard_limit = limits.max_pitch_up_deg.hard_limit;
            break;
        case EnvelopeParameterType::LOAD_FACTOR:
            observation.lower_limit_present = true;
            observation.lower_soft_limit = limits.min_load_factor_g.soft_limit;
            observation.lower_hard_limit = limits.min_load_factor_g.hard_limit;
            observation.upper_limit_present = true;
            observation.upper_soft_limit = limits.max_load_factor_g.soft_limit;
            observation.upper_hard_limit = limits.max_load_factor_g.hard_limit;
            break;
    }

    if (!observation.measurement_valid || observation.measurement_stale) {
        return observation;
    }
    if (measurement.parameter_type == EnvelopeParameterType::BANK_ANGLE) {
        const double bank_magnitude = std::abs(measurement.value);
        observation.warning_active =
            bank_magnitude > aircraft_config_.envelope_limits.max_bank_angle_deg.soft_limit;
        observation.hard_limit_exceeded =
            bank_magnitude > aircraft_config_.envelope_limits.max_bank_angle_deg.hard_limit;
    } else {
        if (observation.lower_limit_present) {
            observation.warning_active = observation.warning_active ||
                measurement.value < observation.lower_soft_limit;
            observation.hard_limit_exceeded = observation.hard_limit_exceeded ||
                measurement.value < observation.lower_hard_limit;
        }
        if (observation.upper_limit_present) {
            observation.warning_active = observation.warning_active ||
                measurement.value > observation.upper_soft_limit;
            observation.hard_limit_exceeded = observation.hard_limit_exceeded ||
                measurement.value > observation.upper_hard_limit;
        }
    }
    return observation;
}

VotedMeasurement FEPRedundantMonitoringChannels::getVotedMeasurement(EnvelopeParameterType type) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto voting_start = std::chrono::steady_clock::now();

    // Collect measurements from all valid channels
    std::vector<ChannelMeasurement> measurements;
    for (const auto& channel : channels_) {
        if (channel->isValid()) {
            ChannelMeasurement m = channel->getMeasurement(type);
            if (m.valid && !isMeasurementStale(m)) {
                measurements.push_back(m);
            }
        }
    }

    // Perform voting
    VotedMeasurement result = performVoting(type, measurements);
    // A bus observation can raise an alert without becoming a control input.
    result.monitoring_only = std::any_of(measurements.begin(), measurements.end(),
        [](const ChannelMeasurement& sample) { return sample.monitoring_only; });

    // Calculate voting duration
    auto voting_end = std::chrono::steady_clock::now();
    auto voting_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        voting_end - voting_start);

    // Check timing compliance
    if (voting_duration > monitoring_config_.max_voting_latency) {
        timing_violations_++;
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "Voting timing violation: " + std::to_string(voting_duration.count())
                      + " us > " + std::to_string(monitoring_config_.max_voting_latency.count() * 1000) + " us");
    }

    // Detect discrepancies between channels
    detectDiscrepancies(type, measurements);

    // Update statistics
    updateStatistics(result, voting_duration);

    // Cache the result
    cached_votes_[type] = result;
    last_voting_time_ = voting_end;

    return result;
}

std::vector<VotedMeasurement> FEPRedundantMonitoringChannels::getAllVotedMeasurements() {
    std::vector<VotedMeasurement> results;
    for (auto type : {EnvelopeParameterType::AIRSPEED, EnvelopeParameterType::AOA,
                     EnvelopeParameterType::BANK_ANGLE}) {
        results.push_back(getVotedMeasurement(type));
    }
    return results;
}

double FEPRedundantMonitoringChannels::getVotedAirspeed() {
    VotedMeasurement result = getVotedMeasurement(EnvelopeParameterType::AIRSPEED);
    return result.valid ? result.voted_value : std::numeric_limits<double>::quiet_NaN();
}

double FEPRedundantMonitoringChannels::getVotedAOA() {
    VotedMeasurement result = getVotedMeasurement(EnvelopeParameterType::AOA);
    return result.valid ? result.voted_value : std::numeric_limits<double>::quiet_NaN();
}

double FEPRedundantMonitoringChannels::getVotedBankAngle() {
    VotedMeasurement result = getVotedMeasurement(EnvelopeParameterType::BANK_ANGLE);
    return result.valid ? result.voted_value : std::numeric_limits<double>::quiet_NaN();
}

bool FEPRedundantMonitoringChannels::isProtectionAvailable() const {
    std::lock_guard<std::mutex> lock(mutex_);
    int active_count = 0;
    for (const auto& channel : channels_) {
        if (channel->isValid()) {
            active_count++;
        }
    }
    return active_count >= monitoring_config_.min_channels_for_protection;
}

bool FEPRedundantMonitoringChannels::isDegradedOperation() const {
    std::lock_guard<std::mutex> lock(mutex_);
    int active_count = 0;
    for (const auto& channel : channels_) {
        if (channel->isValid()) {
            active_count++;
        }
    }
    // Degraded if fewer than full redundancy
    return active_count < monitoring_config_.num_channels;
}

int FEPRedundantMonitoringChannels::getActiveChannelCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    int count = 0;
    for (const auto& channel : channels_) {
        if (channel->isValid()) {
            count++;
        }
    }
    return count;
}

MonitoringChannelHealth FEPRedundantMonitoringChannels::getChannelHealth(int channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (channel_id >= 0 && channel_id < static_cast<int>(channels_.size())) {
        return channels_[channel_id]->getHealth();
    }
    MonitoringChannelHealth invalid;
    invalid.status = MonitoringChannelStatus::FAILED;
    invalid.failure_reason = "Invalid channel ID";
    return invalid;
}

std::vector<MonitoringChannelHealth> FEPRedundantMonitoringChannels::getAllChannelHealth() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<MonitoringChannelHealth> health_list;
    for (const auto& channel : channels_) {
        health_list.push_back(channel->getHealth());
    }
    return health_list;
}

std::vector<ChannelDiscrepancy> FEPRedundantMonitoringChannels::getRecentDiscrepancies(
    size_t max_count) const {
    std::lock_guard<std::mutex> lock(mutex_);
    size_t count = std::min(max_count, discrepancy_history_.size());
    return std::vector<ChannelDiscrepancy>(
        discrepancy_history_.end() - count,
        discrepancy_history_.end());
}

RedundantMonitoringStats FEPRedundantMonitoringChannels::getStatistics() const {
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    RedundantMonitoringStats result = stats_;
    for (size_t channel_id = 0; channel_id < result.channel_update_counts.size(); ++channel_id) {
        result.channel_update_counts[channel_id] +=
            independent_channel_update_counts_[channel_id].load();
    }
    return result;
}

StatusCode FEPRedundantMonitoringChannels::runSelfTest() {
    std::lock_guard<std::mutex> lock(mutex_);

    int passed = 0;
    for (auto& channel : channels_) {
        StatusCode status = channel->runSelfTest();
        if (status == StatusCode::OK) {
            passed++;
        }
    }

    if (passed < monitoring_config_.min_channels_for_protection) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "FEP Redundant Monitoring self test passed: " + std::to_string(passed)
               + " of " + std::to_string(monitoring_config_.num_channels) + " channels");

    return StatusCode::OK;
}

void FEPRedundantMonitoringChannels::setDiscrepancyCallback(
    std::function<void(const ChannelDiscrepancy&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    discrepancy_callback_ = callback;
}

void FEPRedundantMonitoringChannels::setChannelFailureCallback(
    std::function<void(int, const std::string&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    channel_failure_callback_ = callback;
}

std::string FEPRedundantMonitoringChannels::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);

    std::ostringstream report;

    report << "=================================================================\n";
    report << "FEP REDUNDANT MONITORING CHANNELS CERTIFICATION REPORT\n";
    report << "=================================================================\n\n";

    report << "REQUIREMENT COMPLIANCE: SR-FEP-04\n";
    report << "-----------------------------------------------------------------\n";
    report << "The system shall implement redundant monitoring paths for critical\n";
    report << "envelope parameters.\n\n";

    report << "Configuration:\n";
    report << "  Number of Channels: " << monitoring_config_.num_channels << "\n";
    report << "  Minimum for Protection: " << monitoring_config_.min_channels_for_protection << "\n";
    report << "  Voting Algorithm: ";
    switch (monitoring_config_.primary_voting_algorithm) {
        case VotingAlgorithm::MEDIAN_SELECT: report << "Median Select"; break;
        case VotingAlgorithm::MAJORITY_VOTE: report << "Majority Vote"; break;
        case VotingAlgorithm::WEIGHTED_AVERAGE: report << "Weighted Average"; break;
        default: report << "Other"; break;
    }
    report << "\n\n";

    report << "Channel Status:\n";
    for (size_t i = 0; i < channels_.size(); ++i) {
        auto health = channels_[i]->getHealth();
        report << "  Channel " << i << ": ";
        switch (health.status) {
            case MonitoringChannelStatus::ACTIVE: report << "ACTIVE"; break;
            case MonitoringChannelStatus::DEGRADED: report << "DEGRADED"; break;
            case MonitoringChannelStatus::FAILED: report << "FAILED"; break;
            case MonitoringChannelStatus::STANDBY: report << "STANDBY"; break;
            case MonitoringChannelStatus::MAINTENANCE: report << "MAINTENANCE"; break;
        }
        report << " (Health: " << std::fixed << std::setprecision(1)
               << health.health_percentage << "%)\n";
    }
    report << "\n";

    report << "Monitoring Statistics:\n";
    report << "  Total Votes Performed: " << stats_.total_votes_performed << "\n";
    report << "  Votes with Full Redundancy: " << stats_.votes_with_full_redundancy << "\n";
    report << "  Votes with Degraded Redundancy: " << stats_.votes_with_degraded_redundancy << "\n";
    report << "  Voting Failures: " << stats_.votes_failed << "\n";
    report << "  Total Discrepancies: " << stats_.total_discrepancies_detected << "\n";
    report << "  Discrepancies Resolved by Voting: " << stats_.discrepancies_resolved_by_voting << "\n";
    report << "\n";

    report << "Timing Performance:\n";
    report << "  Average Voting Latency: " << std::fixed << std::setprecision(2)
           << stats_.avg_voting_latency_us << " us\n";
    report << "  Maximum Voting Latency: " << stats_.max_voting_latency_us << " us\n";
    report << "  Timing Violations: " << stats_.timing_violations << "\n";
    report << "\n";

    report << "Protection Availability:\n";
    report << "  Overall Availability: " << std::fixed << std::setprecision(2)
           << stats_.protection_availability_percent << "%\n";
    report << "\n";

    int active_count = 0;
    for (const auto& channel : channels_) {
        if (channel->isValid()) {
            active_count++;
        }
    }

    // Compliance summary
    bool compliant = active_count >= monitoring_config_.min_channels_for_protection &&
                     stats_.timing_violations == 0;
    report << "COMPLIANCE STATUS: " << (compliant ? "PASS" : "REVIEW REQUIRED") << "\n";
    report << "=================================================================\n";

    return report.str();
}

bool FEPRedundantMonitoringChannels::meetsTimingRequirements() const {
    return timing_violations_.load() == 0;
}

void FEPRedundantMonitoringChannels::forceChannelFailure(int channel_id, const std::string& reason) {
    std::function<void(int, const std::string&)> failure_callback;
    bool newly_failed = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (channel_id < 0 || channel_id >= static_cast<int>(channels_.size())) {
            return;
        }

        newly_failed = channels_[channel_id]->getHealth().status !=
                       MonitoringChannelStatus::FAILED;
        channels_[channel_id]->markFailed(reason);
        if (newly_failed) {
            failure_callback = channel_failure_callback_;
        }
    }

    AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                   "Channel " + std::to_string(channel_id) +
                   " forced to fail: " + reason);
    if (failure_callback) {
        failure_callback(channel_id, reason);
    }
}

StatusCode FEPRedundantMonitoringChannels::resetChannel(int channel_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (channel_id >= 0 && channel_id < static_cast<int>(channels_.size())) {
        return channels_[channel_id]->attemptRecovery();
    }
    return StatusCode::ERROR_INVALID_PARAMETER;
}

VotedMeasurement FEPRedundantMonitoringChannels::performVoting(
    EnvelopeParameterType type,
    const std::vector<ChannelMeasurement>& measurements) {

    VotedMeasurement result;
    result.parameter_type = type;
    result.voting_timestamp = std::chrono::steady_clock::now();

    // Check for minimum measurements
    if (measurements.size() < static_cast<size_t>(monitoring_config_.min_channels_for_protection)) {
        result.valid = false;
        result.voted_value = std::numeric_limits<double>::quiet_NaN();
        result.confidence = 0.0;
        result.degraded_operation = true;
        result.rejection_reason = "Insufficient valid channels";
        return result;
    }

    // Convert to SensorMeasurement format for voting algorithms
    std::vector<SensorMeasurement> sensor_measurements = convertToSensorMeasurements(measurements);

    // Select voting algorithm based on number of valid measurements
    SensorVotingAlgorithms::VotingResult voting_result;

    if (measurements.size() >= 3) {
        // Use median select for triplex (2oo3 voting)
        voting_result = voting_algorithms_->medianSelectVoting(sensor_measurements);
        result.algorithm_used = VotingAlgorithm::MEDIAN_SELECT;
    } else if (measurements.size() == 2) {
        // Use weighted average for duplex
        voting_result = voting_algorithms_->weightedAverageVoting(sensor_measurements);
        result.algorithm_used = VotingAlgorithm::WEIGHTED_AVERAGE;
    } else {
        // Single channel - pass through with reduced confidence
        voting_result.voted_value = sensor_measurements[0].value;
        voting_result.confidence = sensor_measurements[0].quality_factor * 0.7; // Reduced confidence
        voting_result.degraded_mode = true;
        result.algorithm_used = VotingAlgorithm::SIMPLE_AVERAGE;
    }

    // Populate result
    result.voted_value = voting_result.voted_value;
    result.confidence = std::clamp(voting_result.confidence, 0.0, 1.0);
    result.uncertainty = voting_result.uncertainty;
    double required_confidence = monitoring_config_.min_confidence_required;
    if (measurements.size() < static_cast<size_t>(monitoring_config_.num_channels)) {
        required_confidence *= static_cast<double>(measurements.size()) /
                               static_cast<double>(monitoring_config_.num_channels);
    }
    result.valid = std::isfinite(result.voted_value) &&
                   result.confidence >= required_confidence;
    result.degraded_operation = measurements.size() < static_cast<size_t>(monitoring_config_.num_channels);

    // Record contributing and rejected channels
    for (const auto& m : measurements) {
        bool rejected = false;
        for (const auto& rejected_id : voting_result.rejected_sensors) {
            if (rejected_id == m.source_sensor_id) {
                result.rejected_channels.push_back(m.channel_id);
                rejected = true;
                break;
            }
        }
        if (!rejected) {
            result.contributing_channels.push_back(m.channel_id);
        }
    }

    result.rejection_reason = voting_result.rejection_reason;

    return result;
}

void FEPRedundantMonitoringChannels::detectDiscrepancies(
    EnvelopeParameterType type,
    const std::vector<ChannelMeasurement>& measurements) {

    if (measurements.size() < 2) {
        return; // Need at least 2 channels to detect discrepancy
    }

    double threshold = getDiscrepancyThreshold(type);

    // Compare all channel pairs
    for (size_t i = 0; i < measurements.size(); ++i) {
        for (size_t j = i + 1; j < measurements.size(); ++j) {
            double diff = std::abs(measurements[i].value - measurements[j].value);

            if (diff > threshold) {
                ChannelDiscrepancy discrepancy;
                discrepancy.parameter_type = type;
                discrepancy.channel_a_id = measurements[i].channel_id;
                discrepancy.channel_b_id = measurements[j].channel_id;
                discrepancy.channel_a_value = measurements[i].value;
                discrepancy.channel_b_value = measurements[j].value;
                discrepancy.discrepancy_magnitude = diff;

                // Calculate percentage for non-zero reference
                double ref = std::max(std::abs(measurements[i].value),
                                     std::abs(measurements[j].value));
                discrepancy.discrepancy_percentage = (ref > 0.001) ? (diff / ref * 100.0) : 0.0;

                discrepancy.detection_time = std::chrono::steady_clock::now();
                discrepancy.resolution = "Resolved by voting";
                discrepancy.protection_affected = false;

                logDiscrepancy(discrepancy);

                // Invoke callback if registered
                if (discrepancy_callback_) {
                    discrepancy_callback_(discrepancy);
                }

                // Update statistics
                {
                    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
                    stats_.total_discrepancies_detected++;
                    stats_.discrepancies_resolved_by_voting++;
                    stats_.max_discrepancy_magnitude = std::max(
                        stats_.max_discrepancy_magnitude, diff);
                }

                if (monitoring_config_.log_all_discrepancies) {
                    AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                                  "Channel discrepancy detected: type=" + std::to_string(static_cast<int>(type))
                                  + " ch" + std::to_string(measurements[i].channel_id) + "=" + std::to_string(measurements[i].value)
                                  + " ch" + std::to_string(measurements[j].channel_id) + "=" + std::to_string(measurements[j].value)
                                  + " diff=" + std::to_string(diff));
                }
            }
        }
    }
}

double FEPRedundantMonitoringChannels::getDiscrepancyThreshold(EnvelopeParameterType type) const {
    switch (type) {
        case EnvelopeParameterType::AIRSPEED:
            return monitoring_config_.airspeed_discrepancy_threshold_kts;
        case EnvelopeParameterType::AOA:
            return monitoring_config_.aoa_discrepancy_threshold_deg;
        case EnvelopeParameterType::BANK_ANGLE:
            return monitoring_config_.bank_angle_discrepancy_threshold_deg;
        case EnvelopeParameterType::PITCH_ANGLE:
            return SensorDisagreementLimits::attitude_degrees;
        case EnvelopeParameterType::LOAD_FACTOR:
            return SensorDisagreementLimits::normal_load_g;
        default:
            return 5.0; // Default threshold
    }
}

void FEPRedundantMonitoringChannels::updateStatistics(
    const VotedMeasurement& result,
    std::chrono::microseconds voting_duration) {

    std::lock_guard<std::mutex> stats_lock(stats_mutex_);

    stats_.total_votes_performed++;

    if (result.valid) {
        if (result.degraded_operation) {
            stats_.votes_with_degraded_redundancy++;
        } else {
            stats_.votes_with_full_redundancy++;
        }
    } else {
        stats_.votes_failed++;
    }

    // Update timing statistics
    double duration_us = static_cast<double>(voting_duration.count());
    if (stats_.total_votes_performed == 1) {
        stats_.avg_voting_latency_us = duration_us;
    } else {
        stats_.avg_voting_latency_us =
            (stats_.avg_voting_latency_us * (stats_.total_votes_performed - 1) + duration_us) /
            stats_.total_votes_performed;
    }
    stats_.max_voting_latency_us = std::max(stats_.max_voting_latency_us, duration_us);

    if (voting_duration > monitoring_config_.max_voting_latency) {
        stats_.timing_violations++;
    }

    // Update protection availability
    int active_count = 0;
    for (const auto& channel : channels_) {
        if (channel->isValid()) {
            active_count++;
        }
    }
    if (active_count < monitoring_config_.min_channels_for_protection) {
        stats_.protection_availability_percent =
            (stats_.protection_availability_percent * (stats_.total_votes_performed - 1)) /
            stats_.total_votes_performed;
    }
}

void FEPRedundantMonitoringChannels::logDiscrepancy(const ChannelDiscrepancy& discrepancy) {
    // Thread safety handled by caller
    discrepancy_history_.push_back(discrepancy);

    // Limit history size
    if (discrepancy_history_.size() > MAX_DISCREPANCY_HISTORY) {
        discrepancy_history_.erase(discrepancy_history_.begin());
    }
}

bool FEPRedundantMonitoringChannels::isMeasurementStale(const ChannelMeasurement& measurement) const {
    const auto now = std::chrono::steady_clock::now();
    return measurement.timestamp == TimePoint{} || measurement.timestamp > now ||
           now - measurement.timestamp >= monitoring_config_.max_channel_age;
}

std::vector<SensorMeasurement> FEPRedundantMonitoringChannels::convertToSensorMeasurements(
    const std::vector<ChannelMeasurement>& measurements) const {

    std::vector<SensorMeasurement> result;
    result.reserve(measurements.size());

    for (const auto& m : measurements) {
        SensorMeasurement sm;
        sm.sensor_id = m.source_sensor_id;
        sm.value = m.value;
        sm.uncertainty = m.uncertainty;
        sm.health = SensorHealth::HEALTHY;
        sm.timestamp = m.timestamp;
        sm.quality_factor = m.quality_factor;
        sm.is_valid = m.valid;
        result.push_back(sm);
    }

    return result;
}

// Factory function
std::unique_ptr<FEPRedundantMonitoringChannels> createRedundantMonitoringChannels(
    const AircraftConfiguration& config,
    int num_channels) {

    RedundantMonitoringConfig monitoring_config;
    monitoring_config.num_channels = num_channels;

    return std::make_unique<FEPRedundantMonitoringChannels>(config, monitoring_config);
}

} // namespace ap
