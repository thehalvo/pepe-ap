#include "data_fusion.h"
#include "sensor_disagreement_limits.h"
#include "sensor_fusion_metadata.h"
#include "sensor_sample_validation.h"
#include "sensor_coordinate_transform.h"
#include "sensor_voting_algorithms.h"
#include "arinc429_aircraft_configuration_codec.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <utility>

namespace {

double clampFusionValue(double value) {
    if (!std::isfinite(value)) {
        return 0.0;
    }
    return std::max(0.0, std::min(1.0, value));
}

double stateQuality(const ap::AircraftState& state) {
    const double health = clampFusionValue(state.system_health);
    const double degradation = clampFusionValue(state.sensor_degradation);
    return health * (1.0 - degradation);
}

double normalizeHeading(double value) {
    if (!std::isfinite(value)) {
        return 0.0;
    }
    value = std::fmod(value, 360.0);
    if (value < 0.0) {
        value += 360.0;
    }
    return value;
}

double normalizeLongitude(double value) {
    value = normalizeHeading(value + 180.0) - 180.0;
    if (value == -180.0) {
        return 180.0;
    }
    return value;
}

double circularDelta(double value, double reference) {
    double delta = normalizeHeading(value) - normalizeHeading(reference);
    if (delta > 180.0) {
        delta -= 360.0;
    } else if (delta < -180.0) {
        delta += 360.0;
    }
    return delta;
}

double angularDifferenceDegrees(double first, double second) {
    if (!std::isfinite(first) || !std::isfinite(second)) {
        return std::numeric_limits<double>::infinity();
    }
    return std::abs(std::remainder(first - second, 360.0));
}

bool hasFiniteFusionState(const ap::AircraftState& state) {
    const auto finite_values = {
        state.airspeed,
        state.altitude,
        state.attitude.pitch,
        state.attitude.roll,
        state.attitude.yaw,
        state.pitch_rate,
        state.roll_rate,
        state.yaw_rate,
        state.angle_of_attack,
        state.aoa_rate_deg_per_sec,
        state.sideslip_angle,
        state.heading,
        state.position_x,
        state.position_y,
        state.position_z,
        state.velocity_x,
        state.velocity_y,
        state.velocity_z};
    return std::all_of(finite_values.begin(), finite_values.end(),
                       [](double value) { return std::isfinite(value); });
}

bool isFreshAircraftConfiguration(const ap::AircraftState& state,
                                  ap::TimePoint now) {
    return state.aircraft_configuration_valid &&
           state.aircraft_configuration_timestamp != ap::TimePoint{} &&
           state.aircraft_configuration_timestamp <= now &&
           now - state.aircraft_configuration_timestamp <
               ap::AircraftStatePublisher::maximum_control_state_age &&
           ap::arinc429_aircraft_configuration::hasFiniteConfiguration(state);
}

ap::SensorFusionMetadata metadataForSensorData(
    const ap::SensorData& sensor_data,
    const std::vector<std::string>& additional_sources,
    ap::TimePoint fusion_time) {
    ap::SensorData normalized = sensor_data;
    ap::prepareSensorFusionMetadata(normalized);
    ap::SensorFusionMetadata metadata = normalized.fusion_metadata;

    for (const auto& source_id : additional_sources) {
        ap::addSensorSourceQuality(metadata, source_id,
                                   normalized.signalQuality,
                                   true);
    }
    if (!additional_sources.empty()) {
        metadata.valid = true;
    }
    if (fusion_time != ap::TimePoint()) {
        metadata.fusion_time = fusion_time;
    }
    return metadata;
}

void applyStateQuality(ap::SensorFusionMetadata& metadata,
                       const ap::AircraftState& state) {
    const double quality = stateQuality(state);
    if (!metadata.valid) {
        metadata.valid = true;
        metadata.quality_factor = quality;
        metadata.confidence = quality;
    } else {
        metadata.quality_factor = std::min(
            ap::clampSensorQuality(metadata.quality_factor), quality);
        metadata.confidence = std::min(
            ap::clampSensorQuality(metadata.confidence), quality);
    }
    metadata.degraded = metadata.degraded || quality < 1.0;
}

void applyBusSensorStatus(
    ap::AircraftState& state,
    const std::vector<const ap::DataFusionManager::SensorChannelInput*>& sources,
    const std::array<bool, 2>& accepted) {
    auto& status = state.sensor_status;
    const auto probes = status.physicalAoAChannels();
    for (const auto& probe : probes) probe.clear();
    status.aoa_computed_valid = false;
    bool aggregate_aoa_available = true;
    const auto now = std::chrono::steady_clock::now();
    const auto assign = [&](size_t index, bool& airspeed_valid, double& speed,
                            double& airspeed_quality) {
        const auto& source = *sources[index];
        const auto& data = source.sensor_data;
        const auto& health = data.state.sensor_status;
        // The physical readings must carry the same quality limit as their source.
        const double quality = accepted[index]
            ? std::min(ap::clampSensorQuality(data.signalQuality),
                       ap::clampSensorQuality(data.fusion_metadata.quality_factor))
            : 0.0;
        if (accepted[index]) {
            state.sensor_degradation = std::max(state.sensor_degradation, 1.0 - quality);
        }
        const auto& probe = probes[index];
        probe.sensor_id = source.physical_aoa_sensor_id;
        probe.timestamp = health.aoa_primary_timestamp;
        const bool current_probe = !probe.sensor_id.empty() &&
            health.aoa_primary_sensor_id == probe.sensor_id &&
            ap::isSensorSampleFresh(probe.timestamp, now,
                                    ap::AircraftStatePublisher::maximum_control_state_age);
        const bool aoa_accepted = current_probe && quality > 0.0 && data.aoa_valid &&
            health.any_aoa_valid && !health.all_aoa_invalid;
        probe.reading_available = accepted[index] && current_probe &&
            health.aoa_primary_reading_available && std::isfinite(health.aoa_primary_deg);
        if (probe.reading_available) {
            probe.value = health.aoa_primary_deg;
            probe.quality = std::min(quality, ap::clampSensorQuality(health.aoa_primary_quality));
            probe.valid = aoa_accepted && health.aoa_primary_valid && probe.quality > 0.0 &&
                probe.value >= -20.0 && probe.value <= 30.0;
        }
        // A computed angle includes every accepted bus. Each must be traceable.
        if (accepted[index]) {
            aggregate_aoa_available = aggregate_aoa_available && aoa_accepted &&
                !health.aoa_primary_reading_available && std::isfinite(data.state.angle_of_attack) &&
                data.state.angle_of_attack >= -20.0 && data.state.angle_of_attack <= 30.0;
        }
        airspeed_valid = quality > 0.0 && data.airspeed_valid && health.any_airspeed_valid &&
                         std::isfinite(data.state.airspeed);
        speed = airspeed_valid ? data.state.airspeed : std::numeric_limits<double>::quiet_NaN();
        airspeed_quality = airspeed_valid ? quality : 0.0;
    };
    assign(0, status.airspeed_primary_valid, status.airspeed_primary_kts,
           status.airspeed_primary_quality);
    assign(1, status.airspeed_secondary_valid, status.airspeed_secondary_kts,
           status.airspeed_secondary_quality);
    status.independent_quality_available = true;
    status.airspeed_standby_installed = false;
    status.airspeed_standby_valid = false;
    status.airspeed_standby_kts = std::numeric_limits<double>::quiet_NaN();
    if (status.countValidPhysicalAoASensors() == 0 && aggregate_aoa_available &&
        std::isfinite(state.angle_of_attack) && state.angle_of_attack >= -20.0 &&
        state.angle_of_attack <= 30.0) {
        status.aoa_computed_valid = true;
        status.aoa_computed_deg = state.angle_of_attack;
    }
    status.aoa_degraded = status.countValidPhysicalAoASensors() < 2;
    status.airspeed_degraded = status.airspeed_degraded ||
                              !status.airspeed_primary_valid || !status.airspeed_secondary_valid;
    status.updateAggregateStatus();
}

bool measurementsAgree(double first, double second, double tolerance) {
    return ap::SensorVotingAlgorithms::measurementsAgreeWithinTolerance(
        first, second, tolerance);
}

bool angularRatesAgree(const ap::AircraftState& first, const ap::AircraftState& second) {
    constexpr double limit = ap::SensorDisagreementLimits::angular_rate_degrees_per_second;
    return measurementsAgree(first.pitch_rate, second.pitch_rate, limit) &&
           measurementsAgree(first.roll_rate, second.roll_rate, limit) &&
           measurementsAgree(first.yaw_rate, second.yaw_rate, limit);
}

bool independentMeasurementsAgree(const ap::SensorData& first,
                                  const ap::SensorData& second) {
    if (!ap::AircraftStatePublisher::criticalMeasurementsAgree(
            first.state, second.state)) {
        return false;
    }

    if (first.rates_valid && second.rates_valid &&
        !angularRatesAgree(first.state, second.state)) {
        return false;
    }

    if (first.sideslip_valid && second.sideslip_valid &&
        !measurementsAgree(first.state.sideslip_angle,
                           second.state.sideslip_angle,
                           ap::SensorDisagreementLimits::sideslip_degrees)) {
        return false;
    }

    if (first.gps_valid && second.gps_valid) {
        if (!measurementsAgree(first.state.position.latitude,
                               second.state.position.latitude, 0.001) ||
            !ap::SensorVotingAlgorithms::angularMeasurementsAgreeWithinTolerance(
                first.state.position.longitude,
                second.state.position.longitude, 0.001)) {
            return false;
        }
        if (first.state.position_ecef_valid && second.state.position_ecef_valid &&
            (!measurementsAgree(first.state.position_x, second.state.position_x, 120.0) ||
             !measurementsAgree(first.state.position_y, second.state.position_y, 120.0) ||
             !measurementsAgree(first.state.position_z, second.state.position_z, 120.0))) {
            return false;
        }
    }

    if (first.inertial_velocity_valid && second.inertial_velocity_valid &&
        (!measurementsAgree(first.state.velocity_x, second.state.velocity_x, 5.0) ||
         !measurementsAgree(first.state.velocity_y, second.state.velocity_y, 5.0) ||
         !measurementsAgree(first.state.velocity_z, second.state.velocity_z, 5.0))) {
        return false;
    }

    if (first.state.track_valid && second.state.track_valid &&
        !ap::SensorVotingAlgorithms::angularMeasurementsAgreeWithinTolerance(
            first.state.track, second.state.track, 2.0)) {
        return false;
    }

    return true;
}

}

namespace ap {

DataFusionManager::DataFusionManager()
    : initialized_(false) {
}

DataFusionManager::~DataFusionManager() {
    // Clean up resources
    filters_.clear();
}

StatusCode DataFusionManager::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (filters_.empty()) {
        filters_.reserve(DEFAULT_FILTER_COUNT);
        filter_weights_.reserve(DEFAULT_FILTER_COUNT);
        for (std::size_t filter_index = 0;
             filter_index < DEFAULT_FILTER_COUNT;
             ++filter_index) {
            filters_.push_back(std::make_unique<KalmanFilter>());
            filter_weights_.push_back(1.0);
        }
    } else if (filter_weights_.size() < filters_.size()) {
        filter_weights_.resize(filters_.size(), 1.0);
    }
    
    // Initialize all filters
    bool all_initialized = true;
    
    for (auto& filter : filters_) {
        if (filter->initialize() != StatusCode::OK) {
            all_initialized = false;
            std::cerr << "Failed to initialize data fusion filter" << std::endl;
        }
    }
    
    initialized_ = all_initialized;
    nominal_independent_pair_published_ = false;
    independent_sources_ = {};
    state_publisher_.reset();
    cross_validation_metrics_ = CrossValidationMetrics{};
    airspeed_accuracy_metrics_ = AirspeedAccuracyMetrics{};
    
    return all_initialized ? StatusCode::OK : StatusCode::ERROR_GENERAL;
}

StatusCode DataFusionManager::update(const SensorData& sensor_data,
                                     const SensorData* accuracy_reference) {
    auto update_start = std::chrono::steady_clock::now();
    if (sensor_data.fusion_metadata.unresolved_disagreement) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    if (!AircraftStatePublisher::isFreshSensorSample(sensor_data, update_start)) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    SensorData rejected_sensor_data;
    const SensorData* fusion_input = &sensor_data;
    if (hasGPSAccuracyViolation(sensor_data)) {
        rejected_sensor_data = sensor_data;
        rejectGPSInput(rejected_sensor_data);
        fusion_input = &rejected_sensor_data;
    }

    std::vector<double> configured_weights;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        configured_weights = filter_weights_;
    }
    
    // Update all filters
    std::vector<AircraftState> states;
    std::vector<double> weights;
    states.reserve(filters_.size());
    weights.reserve(filters_.size());
    StatusCode first_filter_error = StatusCode::ERROR_GENERAL;

    for (std::size_t filter_index = 0; filter_index < filters_.size(); ++filter_index) {
        auto& filter = filters_[filter_index];
        StatusCode result = filter->update(*fusion_input);

        if (result == StatusCode::OK && filter->isValid()) {
            const AircraftState state = filter->getFilteredState();
            const double configured_weight = filter_index < configured_weights.size()
                ? configured_weights[filter_index]
                : 1.0;
            const double filter_weight = filter->getFusionWeight();
            const double weight = configured_weight * filter_weight * stateQuality(state);
            if (std::isfinite(weight) && weight > 0.0) {
                states.push_back(state);
                weights.push_back(weight);
            }
        } else if (result != StatusCode::OK &&
                   first_filter_error == StatusCode::ERROR_GENERAL) {
            first_filter_error = result;
        }
    }
    
    // Check if we have any valid states
    if (states.empty()) {
        return first_filter_error;
    }

    const auto filters_complete = std::chrono::steady_clock::now();
    AircraftState combined_state = combineStates(states, weights);
    combined_state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    combined_state.timestamp = fusion_input->timestamp;
    combined_state.oldest_contributing_sample =
        AircraftStatePublisher::oldestContributingSample(*fusion_input);
    SensorFusionMetadata fused_metadata = metadataForSensorData(
        *fusion_input, {}, fusion_input->timestamp);
    applyStateQuality(fused_metadata, combined_state);
    fused_metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;

    return validateAndPublish(combined_state, fused_metadata, states, update_start,
                              filters_complete, 0.0, accuracy_reference);
}

StatusCode DataFusionManager::updateWithIndependentSources(
    const std::vector<SensorChannelInput>& source_inputs,
    const SensorData* accuracy_reference) {
    const auto update_start = std::chrono::steady_clock::now();
    if (std::any_of(source_inputs.begin(), source_inputs.end(), [](const auto& input) {
            return input.sensor_data.fusion_metadata.unresolved_disagreement;
        })) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    std::array<bool, 2> accepted_sources{};
    const bool bus_probes = std::any_of(source_inputs.begin(), source_inputs.end(),
        [](const auto& input) { return !input.physical_aoa_sensor_id.empty(); });
    if (bus_probes &&
        (source_inputs.size() != accepted_sources.size() ||
         source_inputs[0].physical_aoa_sensor_id.empty() ||
         source_inputs[1].physical_aoa_sensor_id.empty() ||
         source_inputs[0].physical_aoa_sensor_id == source_inputs[1].physical_aoa_sensor_id)) {
        return StatusCode::ERROR_INVALID_SOURCE;
    }

    const bool dual = filters_.size() >= 2 && source_inputs.size() <= 2;
    if (bus_probes && !dual) return StatusCode::ERROR_INVALID_SOURCE;
    std::vector<const SensorChannelInput*> channels(filters_.size(), nullptr);
    std::vector<double> configured_weights;
    std::array<IndependentSourceEvidence, 2> history;
    bool fallback_available = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        configured_weights = filter_weights_;
        if (dual) {
            history = independent_sources_;
            fallback_available = nominal_independent_pair_published_;
        }
    }

    // A change in delivery order must not move a sensor to its peer's filter.
    for (size_t i = 0; i < std::min(source_inputs.size(), filters_.size()); ++i) {
        const auto& source = source_inputs[i];
        if (source.source_id.empty()) return StatusCode::ERROR_INVALID_SOURCE;
        size_t slot = i;
        if (dual) {
            if (history[1].source_id == source.source_id) {
                slot = 1;
            } else if (history[0].source_id == source.source_id) {
                slot = 0;
            } else {
                slot = history[0].source_id.empty() ? 0 : 1;
                if (!history[slot].source_id.empty()) return StatusCode::ERROR_INVALID_SOURCE;
                history[slot].source_id = source.source_id;
            }
        } else if (std::any_of(channels.begin(), channels.begin() + i,
                   [&](const auto* prior) { return prior->source_id == source.source_id; })) {
            return StatusCode::ERROR_INVALID_SOURCE;
        }
        if (channels[slot]) return StatusCode::ERROR_INVALID_SOURCE;
        channels[slot] = &source;
    }

    StatusCode first_filter_error = StatusCode::ERROR_GENERAL;
    std::vector<std::optional<SensorData>> prepared_inputs(filters_.size());
    for (size_t i = 0; i < channels.size(); ++i) {
        if (!channels[i]) continue;
        const auto& channel = *channels[i];
        const auto& id = channel.sensor_data.fusion_metadata.source_id;
        if (!channel.valid || (!id.empty() && id != channel.source_id) ||
            (i < configured_weights.size() && configured_weights[i] <= 0.0)) {
            first_filter_error = StatusCode::ERROR_SENSOR_FAILURE;
            continue;
        }
        if (bus_probes) {
            const auto status = AircraftStatePublisher::validateControlSource(
                channel.sensor_data, channel.source_id, update_start);
            if (status != StatusCode::OK) {
                first_filter_error = status;
                continue;
            }
        } else if (!AircraftStatePublisher::isFreshSensorSample(channel.sensor_data, update_start)) {
            first_filter_error = StatusCode::ERROR_TIMING_VIOLATION;
            continue;
        }
        auto& input = prepared_inputs[i].emplace(channel.sensor_data);
        prepareSensorFusionMetadata(input, channel.source_id);
        if (hasGPSAccuracyViolation(input)) rejectGPSInput(input);
    }

    std::optional<size_t> excluded;
    if (dual) {
        const auto consistent_with_history = [&](size_t i) {
            const auto& previous = history[i].last_accepted;
            const auto& current = prepared_inputs[i];
            return previous && current && previous->timestamp != TimePoint{} &&
                   previous->timestamp > update_start - AircraftStatePublisher::maximum_control_state_age &&
                   previous->timestamp <= current->timestamp && current->timestamp <= update_start &&
                   independentMeasurementsAgree(*current, *previous);
        };
        const auto reject_disagreement = [&]() {
            std::vector<AircraftState> measurements;
            for (const auto& input : prepared_inputs) {
                if (input) measurements.push_back(input->state);
            }
            auto metrics = performCrossValidation(measurements);
            metrics.filters_consistent = false;
            std::lock_guard<std::mutex> lock(mutex_);
            cross_validation_metrics_ = metrics;
            return StatusCode::ERROR_SENSOR_FAILURE;
        };

        const bool both = prepared_inputs[0] && prepared_inputs[1];
        const bool agree = both && independentMeasurementsAgree(
            *prepared_inputs[0], *prepared_inputs[1]);
        for (size_t i = 0; i < history.size(); ++i) {
            if (history[i].excluded_at == TimePoint{}) continue;
            // A rejected channel needs a newer reading corroborated by its peer.
            if (!agree || prepared_inputs[i]->timestamp <= history[i].excluded_at) {
                excluded = i;
            }
        }
        if (excluded) {
            if (!consistent_with_history(1 - *excluded)) return reject_disagreement();
        } else if (both && !agree) {
            // With only two sources, a disagreement alone cannot identify the fault.
            if (!history[0].last_accepted || !history[1].last_accepted ||
                history[0].last_accepted->timestamp <= update_start - AircraftStatePublisher::maximum_control_state_age ||
                history[1].last_accepted->timestamp <= update_start - AircraftStatePublisher::maximum_control_state_age) {
                return reject_disagreement();
            }
            const bool first_matches = consistent_with_history(0);
            const bool second_matches = consistent_with_history(1);
            if (first_matches == second_matches) return reject_disagreement();
            excluded = first_matches ? 1 : 0;
        }
        if (excluded) {
            auto& rejected = prepared_inputs[*excluded];
            if (rejected) {
                auto& last_rejection = history[*excluded].excluded_at;
                last_rejection = std::max(last_rejection, rejected->timestamp);
                rejected.reset();
            }
        }
    }

    std::vector<AircraftState> states;
    std::vector<double> weights;
    std::vector<SensorData> accepted_inputs;
    states.reserve(filters_.size());
    weights.reserve(filters_.size());
    accepted_inputs.reserve(filters_.size());

    for (std::size_t filter_index = 0; filter_index < filters_.size(); ++filter_index) {
        if (!prepared_inputs[filter_index]) continue;
        const SensorData& filter_input = *prepared_inputs[filter_index];
        const StatusCode result = filters_[filter_index]->update(filter_input);
        if (result == StatusCode::OK &&
            filters_[filter_index]->isValid()) {
            const AircraftState state =
                filters_[filter_index]->getFilteredState();
            const bool filter_state_current = !bus_probes ||
                state.timestamp == filter_input.timestamp;
            const double configured_weight = filter_index < configured_weights.size()
                ? configured_weights[filter_index]
                : 1.0;
            const double filter_weight =
                filters_[filter_index]->getFusionWeight();
            const double weight = configured_weight * filter_weight *
                                  stateQuality(state);
            if (filter_state_current && std::isfinite(weight) && weight > 0.0) {
                states.push_back(state);
                weights.push_back(weight);
                accepted_inputs.push_back(filter_input);
                if (filter_index < accepted_sources.size()) {
                    accepted_sources[filter_index] = true;
                }
            }
        } else if (result != StatusCode::OK &&
                   first_filter_error == StatusCode::ERROR_GENERAL) {
            first_filter_error = result;
        }
    }

    const auto filters_complete = std::chrono::steady_clock::now();
    if (states.empty()) {
        const auto previous_publication = state_publisher_.getLatestPublication();
        if (excluded) return StatusCode::ERROR_SENSOR_FAILURE;
        if (!bus_probes || filters_.size() != 2 || !fallback_available || !previous_publication) {
            return first_filter_error;
        }

        std::optional<std::size_t> selected;
        double selected_quality = 0.0;
        double fallback_weight = 0.0;
        for (std::size_t index = 0; index < source_inputs.size(); ++index) {
            if (!prepared_inputs[index]) continue;
            const auto& channel = *channels[index];
            const auto& sample = *prepared_inputs[index];
            const double configured_weight = index < configured_weights.size()
                ? configured_weights[index] : 1.0;
            if (!std::isfinite(configured_weight) || configured_weight <= 0.0 ||
                AircraftStatePublisher::validateControlSource(
                    sample, channel.source_id, filters_complete) != StatusCode::OK) {
                continue;
            }
            const double weight = configured_weight * stateQuality(sample.state);
            if (!std::isfinite(weight) || weight <= 0.0) continue;
            const double quality = configured_weight *
                std::min(sample.signalQuality, sample.fusion_metadata.quality_factor);
            if (selected) {
                const auto& prior = *channels[*selected];
                if (sample.timestamp < prior.sensor_data.timestamp ||
                    (sample.timestamp == prior.sensor_data.timestamp &&
                     (quality < selected_quality ||
                      (quality == selected_quality && channel.source_id > prior.source_id)))) {
                    continue;
                }
            }
            selected = index;
            selected_quality = quality;
            fallback_weight = weight;
        }
        if (!selected) return first_filter_error;

        const SensorData& selected_input = *prepared_inputs[*selected];
        if (selected_input.timestamp <= previous_publication->state.timestamp) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        states.push_back(selected_input.state);
        weights.push_back(fallback_weight);
        accepted_inputs.push_back(selected_input);
        accepted_sources[*selected] = true;
    }

    AircraftState combined_state = combineStates(states, weights);
    combined_state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    combined_state.timestamp = accepted_inputs.front().timestamp;
    combined_state.oldest_contributing_sample =
        AircraftStatePublisher::oldestContributingSample(accepted_inputs.front());
    if (bus_probes) {
        applyBusSensorStatus(combined_state, channels, accepted_sources);
    }

    SensorFusionMetadata fused_metadata;
    for (const SensorData& input : accepted_inputs) {
        combined_state.timestamp = std::max(combined_state.timestamp, input.timestamp);
        combined_state.oldest_contributing_sample = std::min(
            combined_state.oldest_contributing_sample,
            AircraftStatePublisher::oldestContributingSample(input));
        SensorData normalized_input = input;
        prepareSensorFusionMetadata(normalized_input);
        mergeSensorFusionMetadata(fused_metadata,
                                  normalized_input.fusion_metadata);
    }
    if (dual) {
        for (std::size_t index = 0; index < accepted_sources.size(); ++index) {
            if (channels[index] && !accepted_sources[index]) {
                addRejectedSensorSource(fused_metadata, channels[index]->source_id);
                addSensorSourceQuality(fused_metadata, channels[index]->source_id,
                                       0.0, false);
                fused_metadata.degraded = true;
            }
        }
    }
    if (fused_metadata.valid) {
        fused_metadata.fusion_time = combined_state.timestamp;
    }
    applyStateQuality(fused_metadata, combined_state);
    fused_metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;

    const StatusCode publication_status = validateAndPublish(
        combined_state, fused_metadata, states, update_start, filters_complete,
        0.0, accuracy_reference);
    if (publication_status == StatusCode::OK && dual) {
        const bool accepted_pair = accepted_sources[0] && accepted_sources[1];
        for (size_t i = 0; i < history.size(); ++i) {
            if (accepted_pair) history[i].excluded_at = {};
            if (accepted_sources[i] && (accepted_pair || excluded) &&
                (!history[i].last_accepted ||
                 prepared_inputs[i]->timestamp > history[i].last_accepted->timestamp)) {
                history[i].last_accepted = std::move(prepared_inputs[i]);
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        independent_sources_ = std::move(history);
        if (bus_probes && accepted_pair) nominal_independent_pair_published_ = true;
    }
    return publication_status;
}

StatusCode DataFusionManager::validateAndPublish(
    AircraftState& combined_state,
    const SensorFusionMetadata& metadata,
    const std::vector<AircraftState>& states,
    TimePoint update_start,
    TimePoint filters_complete,
    double synchronization_offset_ms,
    const SensorData* accuracy_reference) {
    if (metadata.unresolved_disagreement) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    // Configuration is one discrete observation from an accepted channel.
    const AircraftState* configuration = nullptr;
    TimePoint oldest_configuration_sample{};
    bool configuration_required = false;
    for (const auto& state : states) {
        configuration_required |= state.aircraft_configuration_required;
        if (!isFreshAircraftConfiguration(state, update_start)) continue;
        if (!configuration) {
            configuration = &state;
            oldest_configuration_sample = state.aircraft_configuration_timestamp;
        } else if (!arinc429_aircraft_configuration::sameConfiguration(*configuration, state)) {
            return StatusCode::ERROR_SENSOR_FAILURE;
        } else {
            oldest_configuration_sample = std::min(
                oldest_configuration_sample, state.aircraft_configuration_timestamp);
        }
    }
    if (configuration) {
        arinc429_aircraft_configuration::copyConfiguration(*configuration, combined_state);
        combined_state.aircraft_configuration_timestamp = oldest_configuration_sample;
        combined_state.oldest_contributing_sample = std::min(
            combined_state.oldest_contributing_sample, oldest_configuration_sample);
    } else if (configuration_required || combined_state.aircraft_configuration_valid) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    combined_state.aircraft_configuration_required = configuration_required;
    // Use the selected receiver's complete indication, including when only
    // one estimate survived validation. The director acquires FMS paths separately.
    combined_state.approach_captured = combined_state.hasCapturedILS();
    const auto fusion_complete = std::chrono::steady_clock::now();
    auto cross_validation = performCrossValidation(states);
    const auto cross_check_complete = std::chrono::steady_clock::now();
    cross_validation.filters_consistent = cross_validation.filters_consistent &&
        validateFilterConsistencyRequirements(combined_state, states);
    const auto accuracy_validation_time = std::chrono::steady_clock::now();
    const auto reference_assessment = accuracy_reference
        ? SensorAccuracyValidation::assessReferenceSample(
              *accuracy_reference, metadata, combined_state.timestamp,
              accuracy_validation_time)
        : SensorAccuracyValidation::ReferenceAssessment{};
    auto airspeed_accuracy = validateAirspeedAccuracy(
        combined_state, accuracy_reference, reference_assessment,
        accuracy_validation_time);
    const bool attitude_reference_available = accuracy_reference &&
        accuracy_reference->attitude_valid &&
        reference_assessment.status ==
            SensorAccuracyValidation::ReferenceStatus::VALID;
    const bool attitude_accurate = !attitude_reference_available ||
        accuracy_validator_.validateAttitudeAccuracy(
            combined_state.attitude, accuracy_reference->state.attitude);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        cross_validation_metrics_ = cross_validation;
        airspeed_accuracy.validation_count =
            airspeed_accuracy_metrics_.validation_count;
        airspeed_accuracy.violation_count =
            airspeed_accuracy_metrics_.violation_count;
        if (airspeed_accuracy.status == AirspeedAccuracyStatus::WITHIN_TOLERANCE ||
            airspeed_accuracy.status == AirspeedAccuracyStatus::OUTSIDE_TOLERANCE) {
            ++airspeed_accuracy.validation_count;
            if (airspeed_accuracy.status == AirspeedAccuracyStatus::OUTSIDE_TOLERANCE) {
                ++airspeed_accuracy.violation_count;
            }
        }
        airspeed_accuracy_metrics_ = airspeed_accuracy;
    }
    const auto accuracy_complete = std::chrono::steady_clock::now();

    using DurationMs = std::chrono::duration<double, std::milli>;
    const double processing_latency =
        DurationMs(accuracy_complete - update_start).count();
    const bool valid_contributing_timestamp =
        combined_state.oldest_contributing_sample != TimePoint{} &&
        combined_state.oldest_contributing_sample <= combined_state.timestamp &&
        combined_state.timestamp <= accuracy_complete;
    const double pipeline_latency = valid_contributing_timestamp
        ? DurationMs(accuracy_complete - combined_state.oldest_contributing_sample).count()
        : std::numeric_limits<double>::infinity();
    if (!AircraftStatePublisher::isFreshForControl(combined_state, accuracy_complete)) {
        std::cerr << "Data fusion missed the 50 ms deadline. Total " << pipeline_latency
                  << " ms. Input and filters " << DurationMs(filters_complete - update_start).count()
                  << " ms. State fusion " << DurationMs(fusion_complete - filters_complete).count()
                  << " ms. Cross validation " << DurationMs(cross_check_complete - fusion_complete).count()
                  << " ms. Accuracy validation " << DurationMs(accuracy_complete - cross_check_complete).count()
                  << " ms. Processing " << processing_latency
                  << " ms. Synchronization offset " << synchronization_offset_ms
                  << " ms." << std::endl;
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    if (pipeline_latency > 40.0) {
        std::cerr << "Data fusion approaching the 50 ms deadline at " << pipeline_latency << " ms." << std::endl;
    }
    if (!cross_validation.filters_consistent) {
        std::cerr << "Data fusion rejected inconsistent filters. Maximum differences were "
                  << cross_validation.max_attitude_disagreement << " degrees, "
                  << cross_validation.max_position_disagreement << " m and "
                  << cross_validation.max_velocity_disagreement << " m/s." << std::endl;
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    if (airspeed_accuracy.status == AirspeedAccuracyStatus::OUTSIDE_TOLERANCE) {
        std::cerr << "Data fusion rejected an airspeed accuracy error of "
                  << *airspeed_accuracy.absolute_error_knots
                  << " knots against independent reference "
                  << airspeed_accuracy.reference_source_id << "." << std::endl;
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    if (!attitude_accurate) {
        const auto attitude_status = accuracy_validator_.getAccuracyStatus();
        std::cerr << "Data fusion rejected an attitude accuracy error against independent reference. "
                  << "Roll: " << attitude_status.roll_error_degrees
                  << " deg, pitch: " << attitude_status.pitch_error_degrees
                  << " deg. Tolerance: "
                  << SensorAccuracyValidation::ATTITUDE_ACCURACY_TOLERANCE_DEGREES
                  << " deg." << std::endl;
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    return state_publisher_.publish(combined_state, metadata);
}

StatusCode DataFusionManager::updateWithSynchronizedData(
    const SynchronizedSensorData& synchronized_data,
    const SensorData* accuracy_reference) {
    const auto update_start = std::chrono::steady_clock::now();
    if (synchronized_data.fused_data.fusion_metadata.unresolved_disagreement) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    if (!std::isfinite(synchronized_data.max_time_offset_ms) ||
        synchronized_data.max_time_offset_ms < 0.0 ||
        synchronized_data.max_time_offset_ms >= 50.0) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    if (!synchronized_data.sync_quality_acceptable) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    if (!AircraftStatePublisher::isFreshSensorSample(
            synchronized_data.fused_data, update_start)) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    TimePoint oldest = AircraftStatePublisher::oldestContributingSample(
        synchronized_data.fused_data);
    if (synchronized_data.fused_data.state.oldest_contributing_sample == TimePoint{} &&
        synchronized_data.max_time_offset_ms > 0.0) {
        // External synchronizers may supply only a bound on the sample times.
        const auto offset = std::chrono::ceil<TimePoint::duration>(
            std::chrono::duration<double, std::milli>(synchronized_data.max_time_offset_ms));
        const auto target = synchronized_data.sync_timestamp;
        if (target <= update_start - AircraftStatePublisher::maximum_control_state_age + offset) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        oldest = std::min(oldest, target - offset);
    }
    if (synchronized_data.max_time_offset_ms > 5.0) {
        std::cerr << "Time synchronization offset was "
                  << synchronized_data.max_time_offset_ms << " ms." << std::endl;
    }
    SensorData rejected_sensor_data;
    const SensorData* fusion_input = &synchronized_data.fused_data;
    if (hasGPSAccuracyViolation(synchronized_data.fused_data)) {
        rejected_sensor_data = synchronized_data.fused_data;
        rejectGPSInput(rejected_sensor_data);
        fusion_input = &rejected_sensor_data;
    }

    std::vector<double> configured_weights;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        configured_weights = filter_weights_;
    }
    
    // Update all filters with the synchronized sensor data
    std::vector<AircraftState> states;
    std::vector<double> weights;
    states.reserve(filters_.size());
    weights.reserve(filters_.size());

    for (std::size_t filter_index = 0; filter_index < filters_.size(); ++filter_index) {
        auto& filter = filters_[filter_index];
        StatusCode result = filter->update(*fusion_input);

        if (result == StatusCode::OK && filter->isValid()) {
            const AircraftState state = filter->getFilteredState();
            const double configured_weight = filter_index < configured_weights.size()
                ? configured_weights[filter_index]
                : 1.0;
            const double filter_weight = filter->getFusionWeight();
            const double weight = configured_weight * filter_weight * stateQuality(state);
            if (std::isfinite(weight) && weight > 0.0) {
                states.push_back(state);
                weights.push_back(weight);
            }
        }
    }

    const auto filters_complete = std::chrono::steady_clock::now();
    
    // Check if we have any valid states
    if (states.empty()) {
        return StatusCode::ERROR_GENERAL;
    }

    // Combine states from all valid filters
    AircraftState combined_state = combineStates(states, weights);
    combined_state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    combined_state.timestamp = fusion_input->timestamp;
    combined_state.oldest_contributing_sample = oldest;
    SensorFusionMetadata fused_metadata = metadataForSensorData(
        *fusion_input,
        synchronized_data.contributing_sensors,
        synchronized_data.sync_timestamp);
    applyStateQuality(fused_metadata, combined_state);
    fused_metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    
    return validateAndPublish(combined_state, fused_metadata, states, update_start,
                              filters_complete, synchronized_data.max_time_offset_ms,
                              accuracy_reference);
}

AircraftState DataFusionManager::getFusedState() const {
    const auto publication = state_publisher_.getLatestPublication();
    return publication ? publication->state : AircraftState{};
}

FusedStateSnapshot DataFusionManager::getFusedStateSnapshot() const {
    const auto publication = state_publisher_.getLatestPublication();
    return publication
        ? FusedStateSnapshot{publication->state, publication->metadata}
        : FusedStateSnapshot{};
}

SensorFusionMetadata DataFusionManager::getFusedStateMetadata() const {
    const auto publication = state_publisher_.getLatestPublication();
    return publication ? publication->metadata : SensorFusionMetadata{};
}

std::optional<AircraftStatePublication>
DataFusionManager::getLatestPublishedState() const {
    return state_publisher_.getLatestPublication();
}

bool DataFusionManager::isLatestPublishedStateFresh(
    std::chrono::steady_clock::duration maximum_age,
    TimePoint now) const {
    return state_publisher_.isFresh(maximum_age, now);
}

SensorAccuracyValidation::AccuracyStatus
DataFusionManager::getGPSAccuracyStatus() const {
    return accuracy_validator_.getAccuracyStatus();
}

bool DataFusionManager::hasGPSAccuracyViolation(const SensorData& sensor_data) {
    if (!sensor_data.gps_valid || !sensor_data.gps_horizontal_accuracy_valid) {
        return false;
    }

    SensorAccuracyValidation::GPSPosition gps_position{};
    gps_position.latitude_deg = sensor_data.gps_latitude_deg;
    gps_position.longitude_deg = sensor_data.gps_longitude_deg;
    if (gps_position.latitude_deg == 0.0 &&
        gps_position.longitude_deg == 0.0 &&
        (sensor_data.state.position.latitude != 0.0 ||
         sensor_data.state.position.longitude != 0.0)) {
        gps_position.latitude_deg = sensor_data.state.position.latitude;
        gps_position.longitude_deg = sensor_data.state.position.longitude;
    }
    gps_position.horizontal_accuracy_meters =
        sensor_data.gps_horizontal_accuracy_meters;
    gps_position.timestamp = sensor_data.timestamp;

    return !accuracy_validator_.validateGPSPositionAccuracy(gps_position);
}

void DataFusionManager::rejectGPSInput(SensorData& sensor_data) {
    sensor_data.gps_valid = false;
    sensor_data.state.position_ecef_valid = false;
    sensor_data.signalQuality = std::min(
        clampSensorQuality(sensor_data.signalQuality), 0.75);
    sensor_data.state.sensor_degradation = std::max(
        sensor_data.state.sensor_degradation, 0.25);
    addRejectedSensorSource(sensor_data.fusion_metadata, "GPS_POSITION");
    addSensorSourceQuality(sensor_data.fusion_metadata,
                           "GPS_POSITION",
                           0.0,
                           false);
    sensor_data.fusion_metadata.degraded = true;
    if (sensor_data.fusion_metadata.valid) {
        sensor_data.fusion_metadata.quality_factor = std::min(
            clampSensorQuality(sensor_data.fusion_metadata.quality_factor),
            sensor_data.signalQuality);
        sensor_data.fusion_metadata.confidence = std::min(
            clampSensorQuality(sensor_data.fusion_metadata.confidence),
            sensor_data.signalQuality);
    }
}

StatusCode DataFusionManager::addFilter(std::unique_ptr<DataFusionFilter> filter) {
    if (!filter) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (initialized_ && filter->initialize() != StatusCode::OK) {
        return StatusCode::ERROR_GENERAL;
    }
    filters_.push_back(std::move(filter));
    filter_weights_.push_back(1.0);

    return StatusCode::OK;
}

StatusCode DataFusionManager::setFilterWeight(std::size_t filter_index, double weight) {
    if (!std::isfinite(weight) || weight < 0.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (filter_index >= filters_.size()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (filter_weights_.size() < filters_.size()) {
        filter_weights_.resize(filters_.size(), 1.0);
    }
    filter_weights_[filter_index] = weight;
    return StatusCode::OK;
}

double DataFusionManager::getFilterWeight(std::size_t filter_index) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (filter_index >= filter_weights_.size()) {
        return 0.0;
    }
    return filter_weights_[filter_index];
}

int DataFusionManager::getValidFilterCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return std::count_if(filters_.begin(), filters_.end(),
                        [](const auto& filter) { return filter->isValid(); });
}

bool DataFusionManager::isValid() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if we have at least one valid filter
    return initialized_ && std::any_of(filters_.begin(), filters_.end(),
                                     [](const auto& filter) { return filter->isValid(); });
}

AircraftState DataFusionManager::combineStates(
    const std::vector<AircraftState>& states,
    const std::vector<double>& weights) const {
    if (states.empty()) {
        return AircraftState{};
    }

    if (states.size() == 1) {
        return states.front();
    }

    const std::size_t estimate_count = std::min(states.size(), weights.size());
    if (estimate_count == 0) {
        return states.front();
    }

    std::size_t reference_index = 0;
    double reference_weight = weights[0];
    for (std::size_t index = 1; index < estimate_count; ++index) {
        if (weights[index] > reference_weight) {
            reference_index = index;
            reference_weight = weights[index];
        }
    }

    AircraftState combined = states[reference_index];

    const auto weighted_median = [](std::vector<std::pair<double, double>> samples) {
        std::sort(samples.begin(), samples.end(),
                  [](const auto& left, const auto& right) {
                      return left.first < right.first;
                  });
        double total_weight = 0.0;
        for (const auto& sample : samples) {
            total_weight += sample.second;
        }
        if (total_weight <= 0.0) {
            return 0.0;
        }
        double accumulated_weight = 0.0;
        for (const auto& sample : samples) {
            accumulated_weight += sample.second;
            if (accumulated_weight * 2.0 >= total_weight) {
                return sample.first;
            }
        }
        return samples.back().first;
    };

    const auto fuse_linear = [&](const auto& value_getter, double scale, double missing = 0.0) {
        std::vector<std::pair<double, double>> samples;
        samples.reserve(estimate_count);
        for (std::size_t index = 0; index < estimate_count; ++index) {
            const double value = value_getter(states[index]);
            const double weight = weights[index];
            if (std::isfinite(value) && std::isfinite(weight) && weight > 0.0) {
                samples.emplace_back(value, weight);
            }
        }

        if (samples.empty()) {
            const double fallback = value_getter(states[reference_index]);
            return std::isfinite(fallback) ? fallback : missing;
        }

        if (samples.size() == 1) {
            return samples.front().first;
        }
        if (samples.size() == 2) {
            // A pair has no majority. Equal weights must not favor the smaller value.
            const auto& first = samples[0];
            const auto& second = samples[1];
            const double scale_weight = std::max(first.second, second.second);
            const double a = first.second / scale_weight;
            const double b = second.second / scale_weight;
            return (a * first.first + b * second.first) / (a + b);
        }

        const double reference = weighted_median(samples);
        std::vector<std::pair<double, double>> deviations;
        deviations.reserve(samples.size());
        for (const auto& sample : samples) {
            deviations.emplace_back(std::abs(sample.first - reference), sample.second);
        }
        const double median_deviation = weighted_median(deviations);
        const double valid_scale = std::max(std::abs(scale), 1.0e-9);
        const double rejection_limit = std::max(
            valid_scale, 3.0 * 1.4826 * median_deviation);

        double fused_value = 0.0;
        double fused_weight = 0.0;
        for (const auto& sample : samples) {
            const double residual = std::abs(sample.first - reference);
            if (residual > rejection_limit) {
                continue;
            }
            const double consistency_weight =
                1.0 / (1.0 + residual / valid_scale);
            const double effective_weight = sample.second * consistency_weight;
            fused_value += sample.first * effective_weight;
            fused_weight += effective_weight;
        }

        if (fused_weight <= 0.0) {
            return reference;
        }
        return fused_value / fused_weight;
    };

    const auto fuse_circular = [&](const auto& value_getter, double scale) {
        std::size_t anchor_index = reference_index;
        double anchor = value_getter(states[anchor_index]);
        if (!std::isfinite(anchor)) {
            for (std::size_t index = 0; index < estimate_count; ++index) {
                if (std::isfinite(value_getter(states[index]))) {
                    anchor_index = index;
                    anchor = value_getter(states[index]);
                    break;
                }
            }
        }
        if (!std::isfinite(anchor)) {
            return 0.0;
        }

        const double unwrapped = fuse_linear(
            [&](const AircraftState& state) {
                const double value = value_getter(state);
                if (!std::isfinite(value)) {
                    return std::numeric_limits<double>::quiet_NaN();
                }
                return anchor + circularDelta(value, anchor);
            },
            scale);
        return normalizeHeading(unwrapped);
    };

    combined.attitude.pitch = fuse_linear(
        [](const AircraftState& state) { return state.attitude.pitch; }, 2.0);
    combined.attitude.roll = std::remainder(fuse_circular(
        [](const AircraftState& state) { return state.attitude.roll; }, 2.0), 360.0);
    combined.attitude.yaw = fuse_circular(
        [](const AircraftState& state) { return state.attitude.yaw; }, 2.0);
    combined.pitch_rate = fuse_linear(
        [](const AircraftState& state) { return state.pitch_rate; }, 5.0);
    combined.roll_rate = fuse_linear(
        [](const AircraftState& state) { return state.roll_rate; }, 5.0);
    combined.yaw_rate = fuse_linear(
        [](const AircraftState& state) { return state.yaw_rate; }, 5.0);
    combined.nx = fuse_linear(
        [](const AircraftState& state) { return state.nx; }, 0.5);
    combined.ny = fuse_linear(
        [](const AircraftState& state) { return state.ny; }, 0.5);
    const double normal_load = fuse_linear(
        [](const AircraftState& state) { return state.normalLoadFactorG(); },
        0.5, std::numeric_limits<double>::quiet_NaN());
    combined.normal_acceleration_valid = std::isfinite(normal_load);
    combined.nz = combined.normal_acceleration_valid ? normal_load : 1.0;
    combined.load_factor_g = combined.nz;
    combined.airspeed = fuse_linear(
        [](const AircraftState& state) { return state.airspeed; }, 3.0);
    combined.altitude = fuse_linear(
        [](const AircraftState& state) { return state.altitude; }, 50.0);
    combined.angle_of_attack = fuse_linear(
        [](const AircraftState& state) { return state.angle_of_attack; }, 1.0);
    combined.aoa_rate_deg_per_sec = fuse_linear(
        [](const AircraftState& state) { return state.aoa_rate_deg_per_sec; }, 2.0);
    combined.sideslip_angle = fuse_linear(
        [](const AircraftState& state) { return state.sideslip_angle; }, 1.0);
    combined.position_x = fuse_linear(
        [](const AircraftState& state) { return state.position_x; }, 10.0);
    combined.position_y = fuse_linear(
        [](const AircraftState& state) { return state.position_y; }, 10.0);
    combined.position_z = fuse_linear(
        [](const AircraftState& state) { return state.position_z; }, 10.0);
    combined.velocity_x = fuse_linear(
        [](const AircraftState& state) { return state.velocity_x; }, 5.0);
    combined.velocity_y = fuse_linear(
        [](const AircraftState& state) { return state.velocity_y; }, 5.0);
    combined.velocity_z = fuse_linear(
        [](const AircraftState& state) { return state.velocity_z; }, 5.0);
    combined.position_ecef_valid = std::all_of(
        states.begin(), states.begin() + estimate_count,
        [](const AircraftState& state) { return state.position_ecef_valid; });
    if (combined.position_ecef_valid) {
        sensor_coordinates::GeodeticPosition geodetic_position;
        if (sensor_coordinates::ecefToGeodetic(
                {combined.position_x, combined.position_y,
                 combined.position_z}, geodetic_position)) {
            combined.position.latitude = geodetic_position.latitude_deg;
            combined.position.longitude = geodetic_position.longitude_deg;
        }
    }
    combined.position.altitude = combined.altitude;
    combined.radar_altitude = fuse_linear(
        [](const AircraftState& state) { return state.radar_altitude; }, 25.0);
    combined.vertical_speed = fuse_linear(
        [](const AircraftState& state) { return state.vertical_speed; }, 100.0);
    combined.ground_speed = fuse_linear(
        [](const AircraftState& state) { return state.ground_speed; }, 3.0);
    combined.track_valid = std::any_of(states.begin(), states.end(),
        [](const AircraftState& state) { return state.track_valid && std::isfinite(state.track); });
    combined.track = fuse_circular(
        [](const AircraftState& state) {
            return state.track_valid ? state.track : std::numeric_limits<double>::quiet_NaN();
        }, 2.0);
    combined.heading = fuse_circular(
        [](const AircraftState& state) { return state.heading; }, 2.0);
    combined.airspeed_reference = fuse_linear(
        [](const AircraftState& state) { return state.airspeed_reference; }, 3.0);
    combined.flap_position_deg = fuse_linear(
        [](const AircraftState& state) { return state.flap_position_deg; }, 1.0);
    combined.slat_position_deg = fuse_linear(
        [](const AircraftState& state) { return state.slat_position_deg; }, 1.0);
    combined.weight_kg = fuse_linear(
        [](const AircraftState& state) { return state.weight_kg; }, 100.0);
    combined.weight_lbs = fuse_linear(
        [](const AircraftState& state) { return state.weight_lbs; }, 200.0);
    combined.center_of_gravity_pct = fuse_linear(
        [](const AircraftState& state) { return state.center_of_gravity_pct; }, 1.0);
    combined.cg_mac = fuse_linear(
        [](const AircraftState& state) { return state.cg_mac; }, 1.0);
    combined.mach_number = fuse_linear(
        [](const AircraftState& state) { return state.mach_number; }, 0.02);
    combined.thrust_setting_pct = fuse_linear(
        [](const AircraftState& state) { return state.thrust_setting_pct; }, 2.0);
    combined.temperature_c = fuse_linear(
        [](const AircraftState& state) { return state.temperature_c; }, 5.0);
    combined.vertical_acceleration = fuse_linear(
        [](const AircraftState& state) { return state.vertical_acceleration; }, 0.2);
    combined.wind_crosswind_kt = fuse_linear(
        [](const AircraftState& state) { return state.wind_crosswind_kt; }, 3.0);
    combined.vref_landing = fuse_linear(
        [](const AircraftState& state) { return state.vref_landing; }, 3.0);
    combined.vstall_current = fuse_linear(
        [](const AircraftState& state) { return state.vstall_current; }, 3.0);
    combined.vfe_current = fuse_linear(
        [](const AircraftState& state) { return state.vfe_current; }, 3.0);
    combined.vle = fuse_linear(
        [](const AircraftState& state) { return state.vle; }, 3.0);
    combined.vlo_extend = fuse_linear(
        [](const AircraftState& state) { return state.vlo_extend; }, 3.0);
    combined.vlo_retract = fuse_linear(
        [](const AircraftState& state) { return state.vlo_retract; }, 3.0);
    combined.vmo = fuse_linear(
        [](const AircraftState& state) { return state.vmo; }, 3.0);
    combined.radio_altitude = fuse_linear(
        [](const AircraftState& state) { return state.radio_altitude; }, 25.0);
    combined.position.latitude = fuse_linear(
        [](const AircraftState& state) { return state.position.latitude; }, 0.0001);
    combined.position.longitude = normalizeLongitude(fuse_circular(
        [](const AircraftState& state) { return state.position.longitude; }, 0.0001));
    combined.position.altitude = fuse_linear(
        [](const AircraftState& state) { return state.position.altitude; }, 10.0);
    combined.system_health = fuse_linear(
        [](const AircraftState& state) { return state.system_health; }, 0.1);
    combined.sensor_degradation = fuse_linear(
        [](const AircraftState& state) { return state.sensor_degradation; }, 0.1);

    combined.bank_angle = combined.attitude.roll;
    combined.timestamp = states[reference_index].timestamp;
    for (std::size_t index = 0; index < estimate_count; ++index) {
        if (states[index].timestamp > combined.timestamp) {
            combined.timestamp = states[index].timestamp;
        }
    }

    combined.flight_phase = states[reference_index].flight_phase;
    combined.on_ground = states[reference_index].on_ground;
    combined.gear_down = states[reference_index].gear_down;
    combined.flaps_configured = states[reference_index].flaps_configured;
    combined.gear_extended = states[reference_index].gear_extended;
    combined.gear_in_transit = states[reference_index].gear_in_transit;
    combined.flaps_extended = states[reference_index].flaps_extended;
    combined.flap_position = states[reference_index].flap_position;
    combined.nav_valid = states[reference_index].nav_valid;
    combined.localizer_captured = states[reference_index].localizer_captured;
    combined.glideslope_captured = states[reference_index].glideslope_captured;
    combined.engine_operating = states[reference_index].engine_operating;
    combined.envelope_protection_active = false;
    combined.icing_detected = false;
    combined.windshear_detected = false;
    combined.heavy_rain = false;
    combined.gust_intensity = fuse_linear(
        [](const AircraftState& state) { return state.gust_intensity; }, 0.1);
    combined.num_engines_operating = states[reference_index].num_engines_operating;
    combined.sensor_validity_flags = states[reference_index].sensor_validity_flags;

    for (std::size_t index = 0; index < estimate_count; ++index) {
        const AircraftState& state = states[index];
        combined.envelope_protection_active =
            combined.envelope_protection_active || state.envelope_protection_active;
        combined.icing_detected = combined.icing_detected || state.icing_detected;
        combined.windshear_detected = combined.windshear_detected || state.windshear_detected;
        combined.heavy_rain = combined.heavy_rain || state.heavy_rain;
        combined.num_engines_operating = std::min(
            combined.num_engines_operating, state.num_engines_operating);
        combined.sensor_validity_flags &= state.sensor_validity_flags;
    }

    combined.sensor_status = states[reference_index].sensor_status;
    combined.sensor_status.airspeed_primary_valid = true;
    combined.sensor_status.airspeed_secondary_valid = true;
    combined.sensor_status.airspeed_standby_valid = true;
    const auto retainConsistentAoASensorId = [](
        std::string& combined_id, const std::string& source_id) {
        if (combined_id.empty() || source_id.empty() || combined_id != source_id) {
            combined_id.clear();
        }
    };
    for (std::size_t index = 0; index < estimate_count; ++index) {
        const SensorStatus& status = states[index].sensor_status;
        retainConsistentAoASensorId(combined.sensor_status.aoa_primary_sensor_id,
                                    status.aoa_primary_sensor_id);
        retainConsistentAoASensorId(combined.sensor_status.aoa_secondary_sensor_id,
                                    status.aoa_secondary_sensor_id);
        retainConsistentAoASensorId(combined.sensor_status.aoa_tertiary_sensor_id,
                                    status.aoa_tertiary_sensor_id);
        combined.sensor_status.aoa_primary_valid =
            combined.sensor_status.aoa_primary_valid && status.aoa_primary_valid;
        combined.sensor_status.aoa_secondary_valid =
            combined.sensor_status.aoa_secondary_valid && status.aoa_secondary_valid;
        combined.sensor_status.aoa_tertiary_valid =
            combined.sensor_status.aoa_tertiary_valid && status.aoa_tertiary_valid;
        combined.sensor_status.aoa_computed_valid =
            combined.sensor_status.aoa_computed_valid && status.aoa_computed_valid;
        combined.sensor_status.aoa_primary_reading_available =
            combined.sensor_status.aoa_primary_reading_available &&
            status.aoa_primary_reading_available;
        combined.sensor_status.aoa_secondary_reading_available =
            combined.sensor_status.aoa_secondary_reading_available &&
            status.aoa_secondary_reading_available;
        combined.sensor_status.aoa_tertiary_reading_available =
            combined.sensor_status.aoa_tertiary_reading_available &&
            status.aoa_tertiary_reading_available;
        combined.sensor_status.airspeed_primary_valid =
            combined.sensor_status.airspeed_primary_valid && status.airspeed_primary_valid;
        combined.sensor_status.airspeed_secondary_valid =
            combined.sensor_status.airspeed_secondary_valid && status.airspeed_secondary_valid;
        combined.sensor_status.airspeed_standby_valid =
            combined.sensor_status.airspeed_standby_valid &&
            status.hasValidStandbyAirspeed();
        combined.sensor_status.aoa_degraded =
            combined.sensor_status.aoa_degraded || status.aoa_degraded;
        combined.sensor_status.airspeed_degraded =
            combined.sensor_status.airspeed_degraded || status.airspeed_degraded;
    }
    combined.sensor_status.updateAggregateStatus();

    return combined;
}

DataFusionManager::CrossValidationMetrics DataFusionManager::performCrossValidation(
    const std::vector<AircraftState>& states) {
    CrossValidationMetrics metrics{};
    metrics.num_valid_filters = static_cast<int>(states.size());
    metrics.filters_consistent = !states.empty();
    double max_roll_pitch_disagreement = 0.0;
    double max_yaw_heading_disagreement = 0.0;

    for (const AircraftState& state : states) {
        if (!hasFiniteFusionState(state)) {
            metrics.filters_consistent = false;
            metrics.max_attitude_disagreement =
                std::numeric_limits<double>::infinity();
            metrics.max_position_disagreement =
                std::numeric_limits<double>::infinity();
            metrics.max_velocity_disagreement =
                std::numeric_limits<double>::infinity();
            return metrics;
        }
    }

    for (size_t i = 0; i < states.size(); ++i) {
        for (size_t j = i + 1; j < states.size(); ++j) {
            const AircraftState& state1 = states[i];
            const AircraftState& state2 = states[j];

            const double pitch_diff =
                std::abs(state1.attitude.pitch - state2.attitude.pitch);
            const double roll_diff = angularDifferenceDegrees(
                state1.attitude.roll, state2.attitude.roll);
            const double yaw_diff = angularDifferenceDegrees(
                state1.attitude.yaw, state2.attitude.yaw);
            const double heading_diff = angularDifferenceDegrees(
                state1.heading, state2.heading);
            max_roll_pitch_disagreement =
                std::max({max_roll_pitch_disagreement, pitch_diff, roll_diff});
            max_yaw_heading_disagreement =
                std::max({max_yaw_heading_disagreement, yaw_diff, heading_diff});

            metrics.filters_consistent = metrics.filters_consistent &&
                AircraftStatePublisher::criticalMeasurementsAgree(state1, state2) &&
                angularRatesAgree(state1, state2);

            const double altitude_diff_meters =
                (state1.position_ecef_valid && state2.position_ecef_valid)
                    ? state1.position_z - state2.position_z
                    : (state1.altitude - state2.altitude) * sensor_coordinates::METERS_PER_FOOT;
            const double pos_diff = std::hypot(
                std::hypot(state1.position_x - state2.position_x,
                           state1.position_y - state2.position_y),
                altitude_diff_meters);
            metrics.max_position_disagreement =
                std::max(metrics.max_position_disagreement, pos_diff);

            const double vel_diff = std::hypot(
                std::hypot(state1.velocity_x - state2.velocity_x,
                           state1.velocity_y - state2.velocity_y),
                state1.velocity_z - state2.velocity_z);
            metrics.max_velocity_disagreement =
                std::max(metrics.max_velocity_disagreement, vel_diff);
        }
    }

    metrics.max_attitude_disagreement =
        std::max(max_roll_pitch_disagreement, max_yaw_heading_disagreement);
    // Two headings can each be one degree from the fused estimate.
    constexpr double maximum_heading_spread =
        2.0 * SensorAccuracyValidation::HEADING_ACCURACY_TOLERANCE_DEGREES;
    const double POSITION_TOLERANCE = 50.0;  // 50 meters
    const double VELOCITY_TOLERANCE = 10.0;  // 10 m/s
    metrics.filters_consistent =
        metrics.filters_consistent &&
        max_roll_pitch_disagreement <= SensorAccuracyValidation::ATTITUDE_ACCURACY_TOLERANCE_DEGREES &&
        max_yaw_heading_disagreement <= maximum_heading_spread &&
        metrics.max_position_disagreement <= POSITION_TOLERANCE &&
        metrics.max_velocity_disagreement <= VELOCITY_TOLERANCE;

    return metrics;
}

DataFusionManager::CrossValidationMetrics DataFusionManager::getCrossValidationMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return cross_validation_metrics_;
}

DataFusionManager::AirspeedAccuracyMetrics
DataFusionManager::getAirspeedAccuracyMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return airspeed_accuracy_metrics_;
}

DataFusionManager::AirspeedAccuracyMetrics
DataFusionManager::validateAirspeedAccuracy(
    const AircraftState& fused_state,
    const SensorData* reference,
    const SensorAccuracyValidation::ReferenceAssessment& reference_assessment,
    TimePoint validation_time) const {
    AirspeedAccuracyMetrics metrics;
    metrics.timestamp = validation_time;
    if (!reference) {
        return metrics;
    }

    metrics.reference_source_id = reference_assessment.source_id;
    if (reference_assessment.status != SensorAccuracyValidation::ReferenceStatus::VALID) {
        switch (reference_assessment.status) {
            case SensorAccuracyValidation::ReferenceStatus::INVALID:
                metrics.status = AirspeedAccuracyStatus::INVALID_REFERENCE;
                break;
            case SensorAccuracyValidation::ReferenceStatus::STALE:
                metrics.status = AirspeedAccuracyStatus::STALE_REFERENCE;
                break;
            case SensorAccuracyValidation::ReferenceStatus::NON_INDEPENDENT:
                metrics.status = AirspeedAccuracyStatus::NON_INDEPENDENT_REFERENCE;
                break;
            case SensorAccuracyValidation::ReferenceStatus::UNAVAILABLE:
            case SensorAccuracyValidation::ReferenceStatus::VALID:
                metrics.status = AirspeedAccuracyStatus::INVALID_REFERENCE;
                break;
        }
        return metrics;
    }

    if (!reference->airspeed_valid || !std::isfinite(reference->state.airspeed) ||
        reference->state.airspeed < 40.0 || reference->state.airspeed > 500.0 ||
        !std::isfinite(fused_state.airspeed)) {
        metrics.status = AirspeedAccuracyStatus::INVALID_REFERENCE;
        return metrics;
    }

    metrics.fused_airspeed_knots = fused_state.airspeed;
    metrics.reference_airspeed_knots = reference->state.airspeed;
    metrics.absolute_error_knots =
        std::abs(fused_state.airspeed - reference->state.airspeed);
    metrics.status = *metrics.absolute_error_knots <=
        SensorAccuracyValidation::AIRSPEED_ACCURACY_TOLERANCE_KNOTS
        ? AirspeedAccuracyStatus::WITHIN_TOLERANCE
        : AirspeedAccuracyStatus::OUTSIDE_TOLERANCE;
    return metrics;
}

bool DataFusionManager::validateFilterConsistencyRequirements(
    const AircraftState& fused_state,
    const std::vector<AircraftState>& individual_states) const {
    static constexpr double AIRSPEED_CONSISTENCY_TOLERANCE_KNOTS =
        SensorAccuracyValidation::AIRSPEED_ACCURACY_TOLERANCE_KNOTS;
    static constexpr double GPS_POSITION_TOLERANCE_METERS = 10.0;  // ±10m per Section 3.2
    static constexpr double ATTITUDE_TOLERANCE_DEGREES =
        SensorAccuracyValidation::ATTITUDE_ACCURACY_TOLERANCE_DEGREES;
    static constexpr double HEADING_TOLERANCE_DEGREES =
        SensorAccuracyValidation::HEADING_ACCURACY_TOLERANCE_DEGREES;

    if (!hasFiniteFusionState(fused_state)) {
        return false;
    }

    bool consistency_valid = true;
    for (const auto& state : individual_states) {
        const double airspeed_disagreement =
            std::abs(fused_state.airspeed - state.airspeed);
        if (airspeed_disagreement > AIRSPEED_CONSISTENCY_TOLERANCE_KNOTS) {
            std::cerr << "WARNING: Fused airspeed disagrees with a filter estimate by "
                      << airspeed_disagreement << " knots, exceeding the "
                      << AIRSPEED_CONSISTENCY_TOLERANCE_KNOTS
                      << " knot consistency bound" << std::endl;
            consistency_valid = false;
        }

        const double altitude_error_m =
            std::abs(fused_state.altitude - state.altitude) * sensor_coordinates::METERS_PER_FOOT;
        if (altitude_error_m > GPS_POSITION_TOLERANCE_METERS) {
            std::cerr << "WARNING: Fused GPS/altitude accuracy violation: "
                      << altitude_error_m << " meters exceeds ±"
                      << GPS_POSITION_TOLERANCE_METERS << " meters tolerance"
                      << std::endl;
            consistency_valid = false;
        }

        if (fused_state.position_x != 0.0 || fused_state.position_y != 0.0 ||
            state.position_x != 0.0 || state.position_y != 0.0) {
            const double horizontal_error = std::hypot(
                fused_state.position_x - state.position_x,
                fused_state.position_y - state.position_y);
            if (horizontal_error > GPS_POSITION_TOLERANCE_METERS) {
                std::cerr << "WARNING: Fused horizontal position accuracy violation: "
                          << horizontal_error << " meters exceeds ±"
                          << GPS_POSITION_TOLERANCE_METERS << " meters tolerance"
                          << std::endl;
                consistency_valid = false;
            }
        }

        const double pitch_error =
            std::abs(fused_state.attitude.pitch - state.attitude.pitch);
        const double roll_error = angularDifferenceDegrees(
            fused_state.attitude.roll, state.attitude.roll);
        const double yaw_error = angularDifferenceDegrees(
            fused_state.attitude.yaw, state.attitude.yaw);
        const double heading_error = angularDifferenceDegrees(
            fused_state.heading, state.heading);

        if (pitch_error > ATTITUDE_TOLERANCE_DEGREES ||
            roll_error > ATTITUDE_TOLERANCE_DEGREES) {
            std::cerr << "WARNING: Fused attitude accuracy violation. Pitch: "
                      << pitch_error << " deg, roll: " << roll_error
                      << " deg. Tolerance: " << ATTITUDE_TOLERANCE_DEGREES
                      << " deg." << std::endl;
            consistency_valid = false;
        }
        if (yaw_error > HEADING_TOLERANCE_DEGREES ||
            heading_error > HEADING_TOLERANCE_DEGREES) {
            std::cerr << "WARNING: Fused heading accuracy violation. Yaw: "
                      << yaw_error << " deg, heading: " << heading_error
                      << " deg. Tolerance: " << HEADING_TOLERANCE_DEGREES
                      << " deg." << std::endl;
            consistency_valid = false;
        }
    }
    
    // Additional sanity checks for the fused state
    if (fused_state.airspeed < 40.0 || fused_state.airspeed > 500.0) {
        std::cerr << "WARNING: Fused airspeed outside normal range: " << fused_state.airspeed << " knots" << std::endl;
    }
    
    if (fused_state.altitude < -1000.0 || fused_state.altitude > 50000.0) {
        std::cerr << "WARNING: Fused altitude outside normal range: " << fused_state.altitude << " feet" << std::endl;
    }
    
    if (std::abs(fused_state.attitude.pitch) > 60.0 || std::abs(fused_state.attitude.roll) > 90.0) {
        std::cerr << "WARNING: Fused attitude outside normal range - Pitch: " << fused_state.attitude.pitch 
                  << "°, Roll: " << fused_state.attitude.roll << "°" << std::endl;
    }
    return consistency_valid;
}

} // namespace ap
