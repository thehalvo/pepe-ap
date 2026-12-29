#include "periodic_release.h"
#include "sensor_disagreement_limits.h"
#include "arinc429_aircraft_configuration_codec.h"
#include "arinc429_air_data_labels.h"
#include "arinc429_sensor_input_adapter.h"
#include "arinc429_ins_gps_labels.h"
#include "flight_control_computer.h"
#include "sensor_interface.h"
#include "sensor_voting_algorithms.h"
#include "sensor_fusion_metadata.h"
#include "sensor_sample_validation.h"
#include "sensor_coordinate_transform.h"
#include "aircraft_state_publisher.h"
#include "fep_redundant_monitoring_channels.h"
#include "logger.h"
#include <algorithm>
#include <array>
#include <numeric>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <cmath>
#include <iostream>
#include <limits>
#include <utility>
#if defined(__APPLE__)
#include <pthread.h>
#endif

using ap::StatusCode;
using ap::SensorData;
using ap::FlightControlComputer;

namespace avionics {

namespace {

namespace Labels = ap::arinc429_gps_labels;
namespace Configuration = ap::arinc429_aircraft_configuration;

constexpr double METERS_PER_SECOND_PER_KNOT = 0.514444444444444;
constexpr double METERS_PER_SECOND_PER_FOOT_PER_MINUTE = 0.3048 / 60.0;

using SensorRegistrations = std::vector<ap::SensorInterface::SensorSourceRegistration>;

std::string busAoAProbeId(const SensorRegistrations& registrations,
                         const std::string& interface_name) {
    using Sensor = ap::SensorInterface;
    for (const auto& source : registrations) {
        if (source.kind == Sensor::SensorSourceKind::BUS && source.critical &&
            source.type == Sensor::SensorSourceType::ANGLE_OF_ATTACK &&
            source.interface_name == interface_name) {
            return source.physical_sensor_id;
        }
    }
    return {};
}

bool isNormalAccelerationLabel(uint8_t label) {
    return label == ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL ||
           label == static_cast<uint8_t>(ARINC429Label::BODY_NORMAL_ACCEL);
}

void updateEcefPosition(ap::SensorData& sensor_data) {
    auto& state = sensor_data.state;
    sensor_data.gps_valid = std::isfinite(state.position.latitude) &&
        std::isfinite(state.position.longitude) &&
        std::abs(state.position.latitude) <= 90.0 &&
        std::abs(state.position.longitude) <= 180.0;
    state.position_ecef_valid = false;
    if (!sensor_data.gps_valid) {
        return;
    }

    const double altitude_m = std::isfinite(state.altitude)
        ? state.altitude * ap::sensor_coordinates::METERS_PER_FOOT
        : 0.0;
    ap::sensor_coordinates::Vector3 ecef;
    if (!ap::sensor_coordinates::geodeticToEcef(
            state.position.latitude, state.position.longitude,
            altitude_m, ecef)) {
        sensor_data.gps_valid = false;
        return;
    }

    state.position_x = ecef.x;
    state.position_y = ecef.y;
    state.position_z = ecef.z;
    state.position_ecef_valid = true;
}

using SourceMapping = ARINC429SensorInputAdapter::SensorDataMapping;

bool freshVelocity(bool supplied, double value, ap::TimePoint timestamp,
                   ap::TimePoint now, std::chrono::milliseconds maximum_age) {
    return supplied && ap::isSensorSampleFresh(timestamp, now, maximum_age) &&
           std::isfinite(value) && std::abs(value) <= 1000.0;
}

bool hasHorizontalVelocity(const SourceMapping& source, ap::TimePoint now,
                           std::chrono::milliseconds maximum_age) {
    const auto& state = source.sensor_data.state;
    return freshVelocity(source.north_velocity_from_arinc, state.velocity_x,
                         source.north_velocity_timestamp, now, maximum_age) &&
           freshVelocity(source.east_velocity_from_arinc, state.velocity_y,
                         source.east_velocity_timestamp, now, maximum_age);
}

void updateHighPrecisionGPSAccuracyValidity(
    SourceMapping& mapping,
    ap::TimePoint now,
    std::chrono::milliseconds maximum_position_age) {
    const auto position_maximum_age = std::min(
        maximum_position_age,
        std::chrono::milliseconds(
            ap::ARINC429INSGPSValidityRequirements::MAX_GPS_POSITION_AGE_MS));
    const bool position_fresh = mapping.high_precision_gps_position_valid &&
        mapping.latitude_timestamp != ap::TimePoint{} &&
        mapping.longitude_timestamp != ap::TimePoint{} &&
        mapping.latitude_timestamp <= now && mapping.longitude_timestamp <= now &&
        now - mapping.latitude_timestamp <= position_maximum_age &&
        now - mapping.longitude_timestamp <= position_maximum_age;
    const bool accuracy_fresh = mapping.gps_horizontal_accuracy_timestamp != ap::TimePoint{} &&
        mapping.gps_horizontal_accuracy_timestamp <= now &&
        now - mapping.gps_horizontal_accuracy_timestamp <= std::chrono::milliseconds(
            ap::ARINC429INSGPSValidityRequirements::MAX_GPS_FIX_AGE_MS);
    mapping.sensor_data.gps_horizontal_accuracy_valid =
        position_fresh && mapping.gps_horizontal_accuracy_input_valid && accuracy_fresh &&
        mapping.gps_position_sdi == mapping.gps_horizontal_accuracy_sdi &&
        std::isfinite(mapping.sensor_data.gps_horizontal_accuracy_meters) &&
        mapping.sensor_data.gps_horizontal_accuracy_meters >= 0.0;
}

void clearHighPrecisionGPSPosition(SourceMapping& mapping) {
    mapping.high_precision_gps_position_valid = false;
    mapping.latitude_from_arinc = false;
    mapping.longitude_from_arinc = false;
    mapping.sensor_data.gps_valid = false;
    mapping.sensor_data.state.position_ecef_valid = false;
    mapping.sensor_data.gps_horizontal_accuracy_valid = false;
}

bool processGPSPositionTransactionWord(
    SourceMapping& mapping,
    const ARINC429Word& word,
    ap::TimePoint received_at,
    std::chrono::milliseconds maximum_age) {
    constexpr auto labels = Labels::GPS_POSITION_WORD_LABELS;
    constexpr auto maximum_skew = std::chrono::milliseconds(
        ap::ARINC429INSGPSValidityRequirements::MAX_POSITION_WORD_SKEW_MS);
    auto& transaction = mapping.gps_position_transaction;
    if (word.timestamp <= mapping.gps_position_completion_timestamp ||
        word.timestamp < transaction.last_timestamp) {
        return false;
    }

    if (word.getLabel() == labels.front()) {
        transaction = {};
        transaction.start_timestamp = word.timestamp;
        transaction.sdi = word.getSDI();
    }
    if (transaction.start_timestamp == ap::TimePoint{} ||
        transaction.next_word_index >= transaction.components.size() ||
        word.getLabel() != labels[transaction.next_word_index] ||
        word.getSDI() != transaction.sdi ||
        word.timestamp - transaction.start_timestamp >= maximum_skew ||
        received_at - transaction.start_timestamp >
            std::min(maximum_age, std::chrono::milliseconds(
                ap::ARINC429INSGPSValidityRequirements::MAX_GPS_POSITION_AGE_MS))) {
        transaction = {};
        return false;
    }

    transaction.last_timestamp = word.timestamp;
    transaction.components[transaction.next_word_index++] =
        ARINC429Interface::decodeARINC429ToInt(word.getData());
    if (transaction.next_word_index != labels.size()) return false;

    const auto& parts = transaction.components;
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    if (!ap::ARINC429GPSCoordinateCodec::decodeLatitude(parts[0], parts[1], latitude_deg) ||
        !ap::ARINC429GPSCoordinateCodec::decodeLongitude(parts[2], parts[3], longitude_deg)) {
        clearHighPrecisionGPSPosition(mapping);
        transaction = {};
        return false;
    }

    const ap::TimePoint position_timestamp = transaction.start_timestamp;
    mapping.latitude_from_arinc = true;
    mapping.longitude_from_arinc = true;
    mapping.latitude_timestamp = position_timestamp;
    mapping.longitude_timestamp = position_timestamp;
    mapping.gps_position_completion_timestamp = word.timestamp;
    mapping.gps_position_sdi = transaction.sdi;
    mapping.sensor_data.state.position.latitude = latitude_deg;
    mapping.sensor_data.state.position.longitude = longitude_deg;
    mapping.sensor_data.gps_latitude_deg = latitude_deg;
    mapping.sensor_data.gps_longitude_deg = longitude_deg;
    mapping.high_precision_gps_position_valid = true;
    updateHighPrecisionGPSAccuracyValidity(mapping, received_at, maximum_age);
    transaction = {};
    return true;
}

bool hasDownVelocity(const SourceMapping& source, ap::TimePoint now,
                     std::chrono::milliseconds maximum_age) {
    return freshVelocity(source.down_velocity_from_arinc, source.sensor_data.state.velocity_z,
                         source.down_velocity_timestamp, now, maximum_age);
}

void updateInertialVelocityValidity(ap::SensorData& data, const SourceMapping& source,
                                    ap::TimePoint now, std::chrono::milliseconds maximum_age) {
    const bool horizontal = hasHorizontalVelocity(source, now, maximum_age);
    data.inertial_velocity_valid = horizontal && hasDownVelocity(source, now, maximum_age);
    auto& state = data.state;
    state.track = 0.0;
    state.track_valid = horizontal && ap::sensor_coordinates::groundTrackDegrees(
        state.velocity_x, state.velocity_y, state.track);
}

}

ARINC429SensorInputAdapter::ARINC429SensorInputAdapter()
    : ARINC429SensorInputAdapter(Config{}) {}

ARINC429SensorInputAdapter::ARINC429SensorInputAdapter(const Config& config)
    : config_(config)
    , sensor_voting_algorithms_(std::make_unique<ap::SensorVotingAlgorithms>()) {
    last_fcc_update_ = std::chrono::steady_clock::now();
}

ARINC429SensorInputAdapter::~ARINC429SensorInputAdapter() {
    shutdown();
}

StatusCode ARINC429SensorInputAdapter::initialize() {
    if (initialized_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    const auto& priorities = config_.authoritative_source_priority;
    bool invalid_priorities = priorities.size() > MAX_ARINC429_INTERFACES ||
        std::any_of(priorities.begin(), priorities.end(),
                    [](const std::string& source_id) { return source_id.empty(); });
    for (std::size_t index = 0; !invalid_priorities && index < priorities.size(); ++index) {
        invalid_priorities = std::find(priorities.begin(), priorities.begin() + index,
                                       priorities[index]) != priorities.begin() + index;
    }
    // The adapter schedules releases in whole milliseconds.
    if (!std::isfinite(config_.minimum_update_rate_hz) ||
        config_.minimum_update_rate_hz < MINIMUM_UPDATE_RATE_HZ ||
        config_.minimum_update_rate_hz > 1000.0 ||
        config_.stale_data_timeout.count() <= 0 || invalid_priorities) {
        return StatusCode::INVALID_PARAMETER;
    }
    config_.stale_data_timeout = std::min(
        config_.stale_data_timeout, ap::SensorInterface::MAX_BUS_SOURCE_AGE);
    const auto required_history =
        static_cast<size_t>(std::ceil(config_.minimum_update_rate_hz)) + 1;
    config_.max_rate_history_samples =
        std::max(config_.max_rate_history_samples, required_history);
    shutdown_requested_.store(false);

    auto voting_algorithms = std::make_unique<ap::SensorVotingAlgorithms>();
    ap::SensorVotingAlgorithms::VotingConfiguration voting_config;
    voting_config.threshold_percent = 5.0;
    voting_config.noise_factor = 2.0;
    voting_config.enable_adaptive_thresholds = true;
    voting_config.enable_fault_accommodation = true;
    voting_config.min_confidence_required = 0.7;
    voting_config.min_valid_sensors = 1;
    voting_config.enable_analytical_backup = false;
    voting_config.time_consistency_window_ms =
        static_cast<double>(config_.stale_data_timeout.count());
    const StatusCode voting_status = voting_algorithms->initialize(voting_config);
    if (voting_status != StatusCode::OK) {
        return voting_status;
    }
    sensor_voting_algorithms_ = std::move(voting_algorithms);

    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        label_statistics_.clear();

        for (uint8_t label = 200; label <= 219; ++label) {
            label_statistics_[label] = LabelStatistics(static_cast<ARINC429Label>(label));
        }

        for (uint16_t label = 320; label <= 339; ++label) {
            label_statistics_[label] = LabelStatistics(static_cast<ARINC429Label>(label));
        }

        for (uint8_t label = 100; label <= 119; ++label) {
            label_statistics_[label] = LabelStatistics(static_cast<ARINC429Label>(label));
        }

        label_statistics_[ap::arinc429_gps_labels::GPS_HPL] =
            LabelStatistics(static_cast<ARINC429Label>(
                ap::arinc429_gps_labels::GPS_HPL));
        label_statistics_[ap::arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY] =
            LabelStatistics(static_cast<ARINC429Label>(
                ap::arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY));
        label_statistics_[ap::arinc429_ins_labels::INS_EAST_WEST_VELOCITY] =
            LabelStatistics(static_cast<ARINC429Label>(
                ap::arinc429_ins_labels::INS_EAST_WEST_VELOCITY));
        label_statistics_[ap::arinc429_ins_labels::INS_VERTICAL_VELOCITY] =
            LabelStatistics(static_cast<ARINC429Label>(
                ap::arinc429_ins_labels::INS_VERTICAL_VELOCITY));
        if (config_.aircraft_configuration_status_format ==
            AircraftConfigurationStatusFormat::PROJECT_V1) {
            label_statistics_[static_cast<uint8_t>(ARINC429Label::CONFIGURATION_STATUS)] =
                LabelStatistics(ARINC429Label::CONFIGURATION_STATUS);
        }
    }

    {
        std::lock_guard<std::mutex> lock(history_mutex_);
        update_history_.clear();
        update_history_.reserve(config_.max_rate_history_samples);
        last_fcc_update_ = {};
        first_fcc_update_ = {};
        last_accepted_measurement_time_ = {};
    }

    {
        std::lock_guard<std::mutex> lock(sensor_data_mutex_);
        source_sensor_data_.clear();
    }

    {
        std::lock_guard<std::mutex> lock(fep_monitoring_mutex_);
        fep_monitoring_channels_.clear();
        fep_monitoring_.reset();
    }

    initialized_.store(true);
    return StatusCode::OK;
}

StatusCode ARINC429SensorInputAdapter::shutdown() {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    stopReception();

    {
        std::lock_guard<std::mutex> lock(interfaces_mutex_);
        for (const auto& entry : interfaces_) {
            unregisterLabelHandlers(entry.second.get());
        }
        interfaces_.clear();
    }

    {
        std::lock_guard<std::mutex> lock(fcc_mutex_);
        fcc_.reset();
    }

    {
        std::lock_guard<std::mutex> lock(sensor_interface_mutex_);
        sensor_interface_.reset();
        sensor_interface_required_ = false;
        validated_acquisition_.reset();
    }

    {
        std::lock_guard<std::mutex> lock(sensor_data_mutex_);
        source_sensor_data_.clear();
    }

    {
        std::lock_guard<std::mutex> lock(fep_monitoring_mutex_);
        fep_monitoring_channels_.clear();
        fep_monitoring_.reset();
    }

    initialized_.store(false);
    return StatusCode::OK;
}

StatusCode ARINC429SensorInputAdapter::connectARINC429Interface(
    const std::string& name,
    std::shared_ptr<ARINC429Interface> interface) {

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!interface) {
        return StatusCode::INVALID_PARAMETER;
    }

    if (name.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(interfaces_mutex_);

    if (interfaces_.find(name) != interfaces_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }

    if (interfaces_.size() >= MAX_ARINC429_INTERFACES) {
        return StatusCode::RESOURCE_LIMIT_EXCEEDED;
    }

    const StatusCode registration_status = registerLabelHandlers(interface.get(), name);
    if (registration_status != StatusCode::OK) {
        unregisterLabelHandlers(interface.get());
        return registration_status;
    }

    interfaces_[name] = interface;

    {
        std::lock_guard<std::mutex> monitor_lock(fep_monitoring_mutex_);
        int channel_id = -1;
        if (!config_.authoritative_source_priority.empty()) {
            const auto configured = std::find(
                config_.authoritative_source_priority.begin(),
                config_.authoritative_source_priority.end(), name);
            if (configured != config_.authoritative_source_priority.end()) {
                const auto index = std::distance(
                    config_.authoritative_source_priority.begin(), configured);
                if (index < 3) {
                    channel_id = static_cast<int>(index);
                }
            }
        } else {
            for (int candidate = 0; candidate < 3; ++candidate) {
                const bool already_bound = std::any_of(
                    fep_monitoring_channels_.begin(),
                    fep_monitoring_channels_.end(),
                    [candidate](const auto& entry) {
                        return entry.second == candidate;
                    });
                if (!already_bound) {
                    channel_id = candidate;
                    break;
                }
            }
        }
        if (channel_id >= 0) {
            fep_monitoring_channels_[name] = channel_id;
        }
    }

    {
        std::lock_guard<std::mutex> data_lock(sensor_data_mutex_);
        auto& mapping = source_sensor_data_.try_emplace(name).first->second;
        mapping.sensor_data.state.normal_acceleration_valid = false;
    }
    invalidateAcquisition();

    return StatusCode::OK;
}

StatusCode ARINC429SensorInputAdapter::disconnectARINC429Interface(const std::string& name) {
    std::lock_guard<std::mutex> lock(interfaces_mutex_);

    auto it = interfaces_.find(name);
    if (it == interfaces_.end()) {
        return StatusCode::NOT_FOUND;
    }

    unregisterLabelHandlers(it->second.get());

    interfaces_.erase(it);
    {
        std::lock_guard<std::mutex> monitor_lock(fep_monitoring_mutex_);
        fep_monitoring_channels_.erase(name);
    }
    {
        std::lock_guard<std::mutex> data_lock(sensor_data_mutex_);
        source_sensor_data_.erase(name);
    }
    invalidateAcquisition();
    return StatusCode::OK;
}

StatusCode ARINC429SensorInputAdapter::connectFCC(
    std::shared_ptr<ap::FlightControlComputer> fcc, FCCConnection connection) {

    if (!fcc) {
        return StatusCode::INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(fcc_mutex_);
    fcc_ = fcc;
    fcc_connection_ = connection;
    invalidateAcquisition();

    return StatusCode::OK;
}

void ARINC429SensorInputAdapter::invalidateAcquisition() {
    std::lock_guard<std::mutex> lock(sensor_interface_mutex_);
    ++connection_revision_;
    validated_acquisition_.reset();
}

ARINC429SensorInputAdapter::ValidatedAcquisition
ARINC429SensorInputAdapter::acquireForFusion() {
    // Validate on the fusion release. Sampling on a separate timer can add
    // a whole control period before a fresh frame reaches the FCC.
    std::unique_lock<std::mutex> lock(scheduled_acquisition_mutex_, std::try_to_lock);
    if (!lock || !receiving_.load()) return {};
    deliverSensorDataToFCC(true);
    return getValidatedAcquisition();
}

ARINC429SensorInputAdapter::ValidatedAcquisition
ARINC429SensorInputAdapter::getValidatedAcquisition() const {
    std::lock_guard<std::mutex> lock(sensor_interface_mutex_);
    if (!receiving_.load() || !validated_acquisition_ ||
        (sensor_interface_required_ && sensor_interface_.expired())) {
        return {};
    }
    const auto now = std::chrono::steady_clock::now();
    for (const auto& sample : *validated_acquisition_) {
        if (sample.fusion_metadata.valid &&
            !ap::isSensorSampleFresh(sample.timestamp, now, config_.stale_data_timeout)) {
            return {};
        }
    }
    return validated_acquisition_;
}

StatusCode ARINC429SensorInputAdapter::updateFCCWithPublishedState(
    const ap::AircraftStatePublication& publication,
    const ValidatedAcquisition& acquisition) {
    if (!acquisition || acquisition != getValidatedAcquisition()) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    return submitPublishedState(publication, *acquisition);
}

StatusCode ARINC429SensorInputAdapter::updateFCCWithPublishedState(
    const ap::AircraftStatePublication& publication,
    const std::vector<ap::SensorData>& channel_data) {
    {
        std::lock_guard<std::mutex> lock(sensor_interface_mutex_);
        if (sensor_interface_required_) return StatusCode::ERROR_SENSOR_FAILURE;
    }
    return submitPublishedState(publication, channel_data);
}

StatusCode ARINC429SensorInputAdapter::submitPublishedState(
    const ap::AircraftStatePublication& publication,
    const std::vector<ap::SensorData>& channel_data) {
    std::shared_ptr<ap::FlightControlComputer> fcc;
    {
        std::lock_guard<std::mutex> lock(fcc_mutex_);
        fcc = fcc_.lock();
        if (fcc_connection_ == FCCConnection::DIRECT_INPUT) {
            return StatusCode::ERROR_INVALID_STATE;
        }
    }
    if (!fcc) {
        return StatusCode::NOT_CONFIGURED;
    }

    const StatusCode status = fcc->updateSensorData(publication, channel_data);
    if (status == StatusCode::OK) {
        recordAcceptedPublishedState(publication, channel_data);
    }
    return status;
}

StatusCode ARINC429SensorInputAdapter::connectSensorInterface(
    std::shared_ptr<ap::SensorInterface> sensor_interface) {

    if (!sensor_interface) {
        return StatusCode::INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(sensor_interface_mutex_);
    sensor_interface_ = std::move(sensor_interface);
    sensor_interface_required_ = true;
    ++connection_revision_;
    validated_acquisition_.reset();
    return StatusCode::OK;
}

StatusCode ARINC429SensorInputAdapter::disconnectSensorInterface() {
    std::lock_guard<std::mutex> lock(sensor_interface_mutex_);
    if (!sensor_interface_required_) {
        return StatusCode::NOT_FOUND;
    }

    sensor_interface_.reset();
    sensor_interface_required_ = false;
    ++connection_revision_;
    validated_acquisition_.reset();
    return StatusCode::OK;
}

StatusCode ARINC429SensorInputAdapter::connectFEPMonitoring(
    const std::shared_ptr<ap::FEPRedundantMonitoringChannels>& monitoring) {
    if (!monitoring) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::vector<std::pair<std::string, int>> source_bindings;
    {
        std::lock_guard<std::mutex> lock(fep_monitoring_mutex_);
        source_bindings.reserve(fep_monitoring_channels_.size());
        for (const auto& binding : fep_monitoring_channels_) {
            if (binding.second >= 0 &&
                static_cast<size_t>(binding.second) < monitoring->getChannelCount()) {
                source_bindings.push_back(binding);
            }
        }
    }

    std::unordered_map<int, std::string> unique_channels;
    for (const auto& [source_id, channel_id] : source_bindings) {
        const auto inserted = unique_channels.emplace(channel_id, source_id);
        if (!inserted.second && inserted.first->second != source_id) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }
    if (unique_channels.size() != monitoring->getChannelCount()) {
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }
    for (size_t channel_id = 0; channel_id < monitoring->getChannelCount(); ++channel_id) {
        if (unique_channels.find(static_cast<int>(channel_id)) == unique_channels.end()) {
            return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
        }
    }
    for (const auto& [channel_id, source_id] : unique_channels) {
        const StatusCode status = monitoring->bindChannelSourceIdentity(
            channel_id, source_id);
        if (status != StatusCode::OK) {
            return status;
        }
    }

    std::lock_guard<std::mutex> lock(fep_monitoring_mutex_);
    fep_monitoring_ = monitoring;
    return StatusCode::OK;
}

void ARINC429SensorInputAdapter::disconnectFEPMonitoring() {
    std::lock_guard<std::mutex> lock(fep_monitoring_mutex_);
    fep_monitoring_.reset();
}

bool ARINC429SensorInputAdapter::isSensorInterfaceConnected() const {
    std::lock_guard<std::mutex> lock(sensor_interface_mutex_);
    return !sensor_interface_.expired();
}

StatusCode ARINC429SensorInputAdapter::startReception() {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (receiving_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    {
        std::lock_guard<std::mutex> lock(interfaces_mutex_);
        if (interfaces_.empty()) {
            return StatusCode::NOT_CONFIGURED;
        }
        if (config_.require_redundant_sources && interfaces_.size() < 2) {
            return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
        }
    }

    {
        std::lock_guard<std::mutex> lock(history_mutex_);
        update_history_.clear();
        last_fcc_update_ = {};
        first_fcc_update_ = {};
    }
    {
        std::lock_guard<std::mutex> lock(sensor_data_mutex_);
        awaiting_first_frame_ = true;
    }
    shutdown_requested_.store(false);
    receiving_.store(true);

    update_thread_ = std::thread(&ARINC429SensorInputAdapter::updateThreadFunction, this);

    return StatusCode::OK;
}

StatusCode ARINC429SensorInputAdapter::stopReception() {
    if (!receiving_.load()) {
        return StatusCode::OK;
    }

    shutdown_requested_.store(true);
    receiving_.store(false);

    if (update_thread_.joinable()) {
        update_thread_.join();
    }
    invalidateAcquisition();

    return StatusCode::OK;
}

ARINC429SensorInputAdapter::SensorDataMapping
ARINC429SensorInputAdapter::getCurrentSensorData() const {
    std::lock_guard<std::mutex> lock(sensor_data_mutex_);
    return fuseSensorMappingsLocked();
}

std::optional<ap::SensorData>
ARINC429SensorInputAdapter::getValidatedSensorDataForSource(
    const std::string& interface_name) const {
    if (interface_name.empty()) {
        return std::nullopt;
    }

    std::shared_ptr<ap::SensorInterface> sensor_interface;
    {
        std::lock_guard<std::mutex> lock(sensor_interface_mutex_);
        sensor_interface = sensor_interface_.lock();
    }
    const auto probe_id = sensor_interface
        ? busAoAProbeId(sensor_interface->getRegisteredSensorSources(), interface_name)
        : std::string{};
    std::lock_guard<std::mutex> lock(sensor_data_mutex_);
    const auto source = source_sensor_data_.find(interface_name);
    if (source == source_sensor_data_.end()) {
        return std::nullopt;
    }

    return getValidatedSensorDataForSourceLocked(
        interface_name, probe_id, source->second, std::chrono::steady_clock::now());
}

bool ARINC429SensorInputAdapter::hasControlMeasurements(
    const SensorDataMapping& mapping, ap::TimePoint now) const {
    using Sensor = ap::SensorInterface;
    using Type = Sensor::SensorSourceType;
    const auto is_fresh = [now, this](std::chrono::steady_clock::time_point timestamp) {
        return ap::isSensorSampleFresh(timestamp, now, config_.stale_data_timeout);
    };
    return Sensor::sourceSampleCoversType(mapping.sensor_data, Type::AIR_DATA) &&
        Sensor::sourceSampleCoversType(mapping.sensor_data, Type::INERTIAL) &&
        Sensor::sourceSampleCoversType(mapping.sensor_data, Type::ANGLE_OF_ATTACK) &&
        ap::clampSensorQuality(mapping.sensor_data.signalQuality) > 0.0 &&
        mapping.airspeed_from_arinc &&
        is_fresh(mapping.airspeed_timestamp) &&
        mapping.altitude_from_arinc &&
        is_fresh(mapping.altitude_timestamp) &&
        (mapping.mach_timestamp == ap::TimePoint{} ||
         (mapping.mach_from_arinc && is_fresh(mapping.mach_timestamp))) &&
        mapping.attitude_from_arinc &&
        mapping.pitch_from_arinc && is_fresh(mapping.pitch_timestamp) &&
        mapping.roll_from_arinc && is_fresh(mapping.roll_timestamp) &&
        mapping.heading_from_arinc && is_fresh(mapping.heading_timestamp) &&
        mapping.aoa_from_arinc &&
        is_fresh(mapping.aoa_timestamp) &&
        mapping.rates_from_arinc &&
        mapping.pitch_rate_from_arinc && is_fresh(mapping.pitch_rate_timestamp) &&
        mapping.roll_rate_from_arinc && is_fresh(mapping.roll_rate_timestamp) &&
        mapping.yaw_rate_from_arinc && is_fresh(mapping.yaw_rate_timestamp);
}

std::optional<ap::SensorData>
ARINC429SensorInputAdapter::getValidatedSensorDataForSourceLocked(
    const std::string& interface_name,
    const std::string& probe_id,
    const SensorDataMapping& mapping,
    ap::TimePoint now) const {
    if (!hasControlMeasurements(mapping, now)) return std::nullopt;
    const auto is_fresh = [now, this](std::chrono::steady_clock::time_point timestamp) {
        return ap::isSensorSampleFresh(timestamp, now, config_.stale_data_timeout);
    };
    ap::SensorData sensor_data = mapping.sensor_data;
    const bool normal_acceleration_fresh =
        mapping.normal_acceleration_from_arinc &&
        sensor_data.state.normal_acceleration_valid &&
        is_fresh(mapping.normal_acceleration_timestamp) &&
        std::isfinite(sensor_data.state.nz);
    sensor_data.state.normal_acceleration_valid = normal_acceleration_fresh;
    if (normal_acceleration_fresh) {
        sensor_data.state.load_factor_g = sensor_data.state.nz;
    } else {
        sensor_data.state.nz = 1.0;
        sensor_data.state.load_factor_g = 1.0;
    }
    sensor_data.state.aircraft_configuration_valid =
        mapping.configuration_from_arinc &&
        is_fresh(mapping.configuration_timestamp);
    sensor_data.state.aircraft_configuration_required =
        config_.aircraft_configuration_status_format ==
            AircraftConfigurationStatusFormat::PROJECT_V1;
    sensor_data.state.aircraft_configuration_timestamp =
        mapping.configuration_timestamp;
    const bool gps_position_fresh = mapping.latitude_from_arinc &&
        mapping.longitude_from_arinc &&
        is_fresh(mapping.latitude_timestamp) &&
        is_fresh(mapping.longitude_timestamp);
    sensor_data.gps_valid = sensor_data.gps_valid && gps_position_fresh;
    sensor_data.gps_horizontal_accuracy_valid =
        sensor_data.gps_horizontal_accuracy_valid &&
        mapping.high_precision_gps_position_valid && gps_position_fresh &&
        is_fresh(mapping.gps_horizontal_accuracy_timestamp);
    if (sensor_data.gps_valid) {
        updateEcefPosition(sensor_data);
    } else {
        sensor_data.state.position_ecef_valid = false;
    }
    updateInertialVelocityValidity(sensor_data, mapping, now, config_.stale_data_timeout);
    sensor_data.origin = ap::SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    sensor_data.state.origin = ap::SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    sensor_data.fusion_metadata.origin =
        ap::SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    sensor_data.fusion_metadata.source_id = interface_name;
    sensor_data.fusion_metadata.contributing_sources = {interface_name};
    sensor_data.fusion_metadata.valid = true;
    sensor_data.fusion_metadata.quality_factor =
        ap::clampSensorQuality(sensor_data.signalQuality);
    sensor_data.fusion_metadata.confidence =
        sensor_data.fusion_metadata.quality_factor;
    auto& aoa_status = sensor_data.state.sensor_status;
    const auto probes = aoa_status.physicalAoAChannels();
    for (const auto& probe : probes) probe.clear();
    const auto& probe = probes.front();
    probe.sensor_id = probe_id;
    probe.value = sensor_data.state.angle_of_attack;
    probe.quality = sensor_data.fusion_metadata.quality_factor;
    probe.timestamp = mapping.aoa_timestamp;
    probe.reading_available = std::isfinite(probe.value);
    probe.valid = probe.reading_available && probe.value >= -20.0 &&
                  probe.value <= 30.0 && probe.quality > 0.0;
    if (!probe.valid) {
        return std::nullopt;
    }
    aoa_status.updateAggregateStatus();
    sensor_data.timestamp = std::min({
        mapping.airspeed_timestamp,
        mapping.altitude_timestamp,
        mapping.pitch_timestamp,
        mapping.roll_timestamp,
        mapping.heading_timestamp,
        mapping.aoa_timestamp,
        mapping.pitch_rate_timestamp,
        mapping.roll_rate_timestamp,
        mapping.yaw_rate_timestamp});
    // A cached optional measurement must not gain the age of a newer word.
    if (mapping.vertical_speed_from_arinc) {
        sensor_data.timestamp = std::min(sensor_data.timestamp, mapping.vertical_speed_timestamp);
    }
    if (mapping.ground_speed_from_arinc) {
        sensor_data.timestamp = std::min(sensor_data.timestamp, mapping.ground_speed_timestamp);
    }
    if (mapping.mach_from_arinc) {
        sensor_data.timestamp = std::min(sensor_data.timestamp, mapping.mach_timestamp);
    }
    if (normal_acceleration_fresh) {
        sensor_data.timestamp = std::min(
            sensor_data.timestamp, mapping.normal_acceleration_timestamp);
    }
    if (sensor_data.state.aircraft_configuration_valid) {
        sensor_data.timestamp = std::min(
            sensor_data.timestamp, mapping.configuration_timestamp);
    }
    if (sensor_data.gps_valid) {
        sensor_data.timestamp = std::min({
            sensor_data.timestamp,
            mapping.latitude_timestamp,
            mapping.longitude_timestamp});
        if (sensor_data.gps_horizontal_accuracy_valid) {
            sensor_data.timestamp =
                std::min(sensor_data.timestamp, mapping.gps_horizontal_accuracy_timestamp);
        }
    }
    if (sensor_data.state.track_valid || sensor_data.inertial_velocity_valid) {
        sensor_data.timestamp = std::min({sensor_data.timestamp,
            mapping.north_velocity_timestamp, mapping.east_velocity_timestamp});
    }
    if (sensor_data.inertial_velocity_valid) {
        sensor_data.timestamp = std::min(sensor_data.timestamp, mapping.down_velocity_timestamp);
    }
    if (sensor_data.state.oldest_contributing_sample == ap::TimePoint{} ||
        sensor_data.timestamp < sensor_data.state.oldest_contributing_sample) {
        sensor_data.state.oldest_contributing_sample = sensor_data.timestamp;
    }
    sensor_data.state.timestamp = sensor_data.timestamp;
    sensor_data.fusion_metadata.fusion_time = sensor_data.timestamp;
    return sensor_data;
}

std::vector<ap::SensorData>
ARINC429SensorInputAdapter::selectFCCSensorInputs(
    const std::vector<std::string>& source_candidates,
    const std::vector<std::optional<ap::SensorData>>& source_snapshot) const {
    if (source_candidates.empty() || source_snapshot.size() != source_candidates.size()) {
        return {};
    }

    const auto sample_for = [&](std::size_t index) -> const ap::SensorData* {
        const auto& sample = source_snapshot[index];
        return sample && sample->fusion_metadata.valid &&
               sample->fusion_metadata.source_id == source_candidates[index]
            ? &*sample : nullptr;
    };
    const auto make_invalid_sample = [](const std::string& source_id) {
        ap::SensorData sample;
        sample.timestamp = ap::TimePoint{};
        sample.state.timestamp = ap::TimePoint{};
        sample.origin = ap::SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        sample.state.origin = ap::SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        sample.fusion_metadata.origin =
            ap::SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
        sample.fusion_metadata.source_id = source_id;
        return sample;
    };

    // A surviving member of the preferred pair always keeps its own slot.
    const auto* primary = sample_for(0);
    if (source_candidates.size() == 1) {
        if (primary) return {*primary};
        return {};
    }
    const auto* secondary = sample_for(1);
    if (!primary && !secondary) {
        // A spare may supply standalone input while retaining its own identity.
        for (std::size_t i = 2; i < source_candidates.size(); ++i) {
            if (const auto* spare = sample_for(i)) return {*spare};
        }
    }

    std::vector<ap::SensorData> selected;
    selected.reserve(2);
    selected.push_back(primary ? *primary : make_invalid_sample(source_candidates[0]));
    selected.push_back(secondary ? *secondary : make_invalid_sample(source_candidates[1]));
    return selected;
}

ARINC429SensorInputAdapter::ComplianceStatus
ARINC429SensorInputAdapter::getComplianceStatus() const {
    ComplianceStatus status;

    const double current_rate = getCurrentUpdateRateHz();
    status.current_update_rate_hz = current_rate;
    status.minimum_observed_rate_hz = minimum_observed_rate_hz_.load();
    status.maximum_observed_rate_hz = maximum_observed_rate_hz_.load();
    status.total_words_received = total_words_received_.load();
    status.total_fcc_updates = total_fcc_updates_.load();
    status.missed_updates = missed_updates_.load();

    {
        std::lock_guard<std::mutex> lock(interfaces_mutex_);
        status.redundancy_configured =
            !config_.require_redundant_sources || interfaces_.size() >= 2;
    }

    status.minimum_rate_met = (current_rate >= config_.minimum_update_rate_hz);
    status.all_labels_receiving = areAllRequiredLabelsReceiving();

    {
        std::lock_guard<std::mutex> lock(sensor_data_mutex_);
        const auto activity = assessSourcesLocked(fuseSensorMappingsLocked());
        status.data_valid = activity.data_valid;
        status.active_source_count = activity.active_count;
        status.redundant_sources_available = activity.redundant;
        status.degraded_redundancy = config_.require_redundant_sources &&
                                      status.active_source_count > 0 &&
                                      !status.redundant_sources_available;
    }

    status.ir_fcc_01_compliant = status.minimum_rate_met &&
                                  status.all_labels_receiving &&
                                  status.data_valid &&
                                  status.redundancy_configured &&
                                  (!config_.require_redundant_sources ||
                                   status.redundant_sources_available);

    status.last_compliance_check = std::chrono::steady_clock::now();

    std::ostringstream details;
    details << "IR-FCC-01 Compliance: " << (status.ir_fcc_01_compliant ? "PASS" : "FAIL") << "\n";
    details << "  Update Rate: " << std::fixed << std::setprecision(2) << current_rate;
    details << " Hz (min required: " << config_.minimum_update_rate_hz << " Hz)\n";
    details << "  All Labels Receiving: " << (status.all_labels_receiving ? "YES" : "NO") << "\n";
    details << "  Data Valid: " << (status.data_valid ? "YES" : "NO") << "\n";
    details << "  Redundancy Configured: "
            << (status.redundancy_configured ? "YES" : "NO") << "\n";
    details << "  Redundant Sources Available: "
            << (status.redundant_sources_available ? "YES" : "NO") << "\n";
    details << "  Active Source Count: " << status.active_source_count << "\n";
    details << "  Degraded Redundancy: "
            << (status.degraded_redundancy ? "YES" : "NO") << "\n";
    details << "  Total Words Received: " << status.total_words_received << "\n";
    details << "  Total FCC Updates: " << status.total_fcc_updates << "\n";
    details << "  Missed Updates: " << status.missed_updates << "\n";
    status.compliance_details = details.str();

    return status;
}

bool ARINC429SensorInputAdapter::isIRFCC01Compliant() const {
    const double rate = getCurrentUpdateRateHz();
    if (rate < config_.minimum_update_rate_hz) {
        return false;
    }

    if (!areAllRequiredLabelsReceiving()) {
        return false;
    }

    std::lock_guard<std::mutex> lock(sensor_data_mutex_);
    const auto activity = assessSourcesLocked(fuseSensorMappingsLocked());
    return activity.data_valid && (!config_.require_redundant_sources || activity.redundant);
}

ARINC429SensorInputAdapter::LabelStatistics
ARINC429SensorInputAdapter::getLabelStatistics(ARINC429Label label) const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    auto it = label_statistics_.find(static_cast<uint8_t>(label));
    if (it != label_statistics_.end()) {
        return it->second;
    }
    return LabelStatistics(label);
}

std::unordered_map<uint8_t, ARINC429SensorInputAdapter::LabelStatistics>
ARINC429SensorInputAdapter::getAllLabelStatistics() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return label_statistics_;
}

double ARINC429SensorInputAdapter::getCurrentUpdateRateHz() const {
    if (!config_.enable_rate_monitoring) {
        return 0.0;
    }

    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(history_mutex_);
    return getCurrentUpdateRateHzLocked(now);
}

double ARINC429SensorInputAdapter::getCurrentUpdateRateHzLocked(
    ap::TimePoint now) const {
    if (!config_.enable_rate_monitoring) {
        return 0.0;
    }

    if (first_fcc_update_ == std::chrono::steady_clock::time_point{} ||
        now - first_fcc_update_ < std::chrono::seconds(1)) {
        return 0.0;
    }
    if (update_history_.empty()) {
        return 0.0;
    }
    const auto cutoff = now - std::chrono::seconds(1);
    const auto first = std::upper_bound(update_history_.begin(), update_history_.end(), cutoff);
    const auto accepted_in_window = std::distance(first, update_history_.end());
    const double rate = static_cast<double>(accepted_in_window);
    const auto age = now - last_fcc_update_;
    const auto maximum_idle_age = std::min(
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            ap::FlightControlComputer::maximum_publication_age),
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            config_.stale_data_timeout));
    if (age >= maximum_idle_age) {
        return 0.0;
    }
    return rate;
}

std::string ARINC429SensorInputAdapter::generateComplianceReport() const {
    std::ostringstream report;
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);

    report << "IR-FCC-01 ARINC 429 Sensor Input Compliance Report\n";
    report << "==================================================\n";
    report << "Generated: " << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") << "\n\n";

    auto status = getComplianceStatus();

    report << "COMPLIANCE STATUS: " << (status.ir_fcc_01_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    report << "Requirement: IR-FCC-01\n";
    report << "  Description: The system shall receive sensor data via ARINC 429\n";
    report << "               or equivalent avionic data bus at a minimum rate of 50 Hz.\n\n";

    report << "Update Rate Metrics:\n";
    report << "  Required Minimum Rate: " << config_.minimum_update_rate_hz << " Hz\n";
    report << "  Current Update Rate:   " << std::fixed << std::setprecision(2)
           << status.current_update_rate_hz << " Hz\n";
    report << "  Minimum Observed Rate: " << status.minimum_observed_rate_hz << " Hz\n";
    report << "  Maximum Observed Rate: " << status.maximum_observed_rate_hz << " Hz\n";
    report << "  Rate Requirement Met:  " << (status.minimum_rate_met ? "YES" : "NO") << "\n\n";

    report << "Data Reception Statistics:\n";
    report << "  Total ARINC 429 Words Received: " << status.total_words_received << "\n";
    report << "  Total FCC Sensor Updates:       " << status.total_fcc_updates << "\n";
    report << "  Missed Update Cycles:           " << status.missed_updates << "\n";
    report << "  All Required Labels Active:     " << (status.all_labels_receiving ? "YES" : "NO") << "\n";
    report << "  Sensor Data Valid:              " << (status.data_valid ? "YES" : "NO") << "\n\n";

    {
        std::lock_guard<std::mutex> lock(interfaces_mutex_);
        report << "Connected ARINC 429 Interfaces: " << interfaces_.size() << "\n";
        for (const auto& pair : interfaces_) {
            report << "  " << pair.first;
            if (pair.second && pair.second->isHealthy()) {
                report << " (HEALTHY)";
            } else {
                report << " (DEGRADED)";
            }
            report << "\n";
        }
    }
    report << "\n";

    report << "Label Reception Status:\n";
    report << "  Air Data Labels (200-219):\n";
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        for (uint8_t label = 200; label <= 219; ++label) {
            auto it = label_statistics_.find(label);
            if (it != label_statistics_.end() && it->second.words_received.load() > 0) {
                report << "    Label " << static_cast<int>(label) << ": "
                       << it->second.words_received.load() << " words, "
                       << std::fixed << std::setprecision(1)
                       << it->second.average_update_rate_hz << " Hz avg\n";
            }
        }

        report << "  AHRS Labels (320-339):\n";
        for (uint8_t label = 320 - 256; label <= 339 - 256; ++label) {
            uint8_t actual_label = label + 256;
            auto it = label_statistics_.find(actual_label);
            if (it != label_statistics_.end() && it->second.words_received.load() > 0) {
                report << "    Label " << static_cast<int>(actual_label) << ": "
                       << it->second.words_received.load() << " words, "
                       << std::fixed << std::setprecision(1)
                       << it->second.average_update_rate_hz << " Hz avg\n";
            }
        }
    }

    report << "\nSensor Data Source Attribution:\n";
    {
        const auto snapshot = getCurrentSensorData();
        report << "  Airspeed from ARINC 429:       "
               << (snapshot.airspeed_from_arinc ? "YES" : "NO") << "\n";
        report << "  Altitude from ARINC 429:       "
               << (snapshot.altitude_from_arinc ? "YES" : "NO") << "\n";
        report << "  Attitude from ARINC 429:       "
               << (snapshot.attitude_from_arinc ? "YES" : "NO") << "\n";
        report << "  AoA from ARINC 429:            "
               << (snapshot.aoa_from_arinc ? "YES" : "NO") << "\n";
        report << "  Angular Rates from ARINC 429:  "
               << (snapshot.rates_from_arinc ? "YES" : "NO") << "\n";
        report << "  Vertical Speed from ARINC 429: "
               << (snapshot.vertical_speed_from_arinc ? "YES" : "NO") << "\n";
        report << "  Heading from ARINC 429:        "
               << (snapshot.heading_from_arinc ? "YES" : "NO") << "\n";
    }

    report << "\nDO-178C Certification Notes:\n";
    report << "  This report provides evidence of IR-FCC-01 compliance for the\n";
    report << "  ARINC 429 sensor input path to the Flight Control Computer.\n";
    report << "  The 50 Hz minimum update rate ensures stable autopilot control\n";
    report << "  loops per FR-FCC-03 actuator command rate requirements.\n";

    return report.str();
}

bool ARINC429SensorInputAdapter::generateHTMLComplianceReport(const std::string& filename) const {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return false;
    }

    auto status = getComplianceStatus();
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);

    file << "<!DOCTYPE html>\n<html>\n<head>\n";
    file << "<title>IR-FCC-01 ARINC 429 Compliance Report</title>\n";
    file << "<style>\n";
    file << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    file << "h1 { color: #333; }\n";
    file << ".compliant { color: green; font-weight: bold; }\n";
    file << ".non-compliant { color: red; font-weight: bold; }\n";
    file << "table { border-collapse: collapse; margin: 10px 0; }\n";
    file << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    file << "th { background-color: #4CAF50; color: white; }\n";
    file << ".metric { background-color: #f9f9f9; }\n";
    file << "</style>\n</head>\n<body>\n";

    file << "<h1>IR-FCC-01 ARINC 429 Sensor Input Compliance Report</h1>\n";
    file << "<p>Generated: " << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") << "</p>\n";

    file << "<h2>Compliance Status: <span class=\""
         << (status.ir_fcc_01_compliant ? "compliant\">COMPLIANT" : "non-compliant\">NON-COMPLIANT")
         << "</span></h2>\n";

    file << "<h3>Requirement IR-FCC-01</h3>\n";
    file << "<p>The system shall receive sensor data via ARINC 429 or equivalent avionic ";
    file << "data bus at a minimum rate of 50 Hz.</p>\n";

    file << "<h3>Update Rate Metrics</h3>\n";
    file << "<table>\n";
    file << "<tr><th>Metric</th><th>Value</th><th>Requirement</th><th>Status</th></tr>\n";
    file << "<tr class=\"metric\"><td>Current Update Rate</td><td>"
         << std::fixed << std::setprecision(2) << status.current_update_rate_hz << " Hz</td>"
         << "<td>>= 50 Hz</td><td>" << (status.minimum_rate_met ? "PASS" : "FAIL") << "</td></tr>\n";
    file << "<tr><td>Minimum Observed Rate</td><td>"
         << status.minimum_observed_rate_hz << " Hz</td><td></td><td></td></tr>\n";
    file << "<tr class=\"metric\"><td>Maximum Observed Rate</td><td>"
         << status.maximum_observed_rate_hz << " Hz</td><td></td><td></td></tr>\n";
    file << "</table>\n";

    file << "<h3>Data Reception Statistics</h3>\n";
    file << "<table>\n";
    file << "<tr><th>Metric</th><th>Value</th></tr>\n";
    file << "<tr class=\"metric\"><td>Total ARINC 429 Words Received</td><td>"
         << status.total_words_received << "</td></tr>\n";
    file << "<tr><td>Total FCC Sensor Updates</td><td>"
         << status.total_fcc_updates << "</td></tr>\n";
    file << "<tr class=\"metric\"><td>Missed Update Cycles</td><td>"
         << status.missed_updates << "</td></tr>\n";
    file << "<tr><td>All Required Labels Active</td><td>"
         << (status.all_labels_receiving ? "YES" : "NO") << "</td></tr>\n";
    file << "</table>\n";

    file << "</body>\n</html>\n";

    file.close();
    return true;
}

void ARINC429SensorInputAdapter::setSensorDataCallback(
    std::function<void(const ap::SensorData&)> callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    sensor_data_callback_ = std::move(callback);
}

void ARINC429SensorInputAdapter::setComplianceCallback(
    std::function<void(const ComplianceStatus&)> callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    compliance_callback_ = std::move(callback);
}

void ARINC429SensorInputAdapter::resetStatistics() {
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        for (auto& pair : label_statistics_) {
            pair.second.words_received.store(0);
            pair.second.parity_errors.store(0);
            pair.second.ssm_failures.store(0);
            pair.second.stale_data_events.store(0);
            pair.second.average_update_rate_hz = 0.0;
            pair.second.minimum_update_rate_hz = 0.0;
            pair.second.maximum_update_rate_hz = 0.0;
        }
    }

    total_words_received_.store(0);
    missed_updates_.store(0);

    {
        std::lock_guard<std::mutex> lock(history_mutex_);
        update_history_.clear();
        last_fcc_update_ = {};
        first_fcc_update_ = {};
        total_fcc_updates_.store(0);
        minimum_observed_rate_hz_.store(1000.0);
        maximum_observed_rate_hz_.store(0.0);
    }
}

size_t ARINC429SensorInputAdapter::getConnectedInterfaceCount() const {
    std::lock_guard<std::mutex> lock(interfaces_mutex_);
    return interfaces_.size();
}

bool ARINC429SensorInputAdapter::areAllRequiredLabelsReceiving() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);

    const auto now = std::chrono::steady_clock::now();
    const auto received_recently = [this, now](ARINC429Label label) {
        const auto entry = label_statistics_.find(static_cast<uint8_t>(label));
        return entry != label_statistics_.end() &&
               entry->second.last_reception != std::chrono::steady_clock::time_point{} &&
               now >= entry->second.last_reception &&
               now - entry->second.last_reception <= config_.stale_data_timeout;
    };

    const bool heading_received =
        received_recently(ARINC429Label::MAGNETIC_HEADING) ||
        received_recently(ARINC429Label::TRUE_HEADING);
    const bool configuration_received =
        config_.aircraft_configuration_status_format ==
            AircraftConfigurationStatusFormat::UNSPECIFIED ||
        received_recently(ARINC429Label::CONFIGURATION_STATUS);
    return received_recently(ARINC429Label::COMPUTED_AIRSPEED) &&
           received_recently(ARINC429Label::BAROMETRIC_ALTITUDE) &&
           received_recently(ARINC429Label::PITCH_ANGLE) &&
           received_recently(ARINC429Label::ROLL_ANGLE) &&
           heading_received &&
           received_recently(ARINC429Label::ANGLE_OF_ATTACK) &&
           received_recently(ARINC429Label::PITCH_RATE) &&
           received_recently(ARINC429Label::ROLL_RATE) &&
           received_recently(ARINC429Label::YAW_RATE) &&
           configuration_received;
}

void ARINC429SensorInputAdapter::updateThreadFunction() {
#if defined(__APPLE__)
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif

    auto next_update = std::chrono::steady_clock::now();
    const auto update_period = std::chrono::milliseconds(
        static_cast<int>(1000.0 / config_.minimum_update_rate_hz));

    bool has_completed_cycle = false;
    uint64_t previous_accepted_updates = total_fcc_updates_.load();
    while (!shutdown_requested_.load() && receiving_.load()) {
        deliverSensorDataToFCC(false);
        calculateUpdateRate();
        checkComplianceStatus();

        const uint64_t accepted_updates = total_fcc_updates_.load();
        if (has_completed_cycle && accepted_updates == previous_accepted_updates) {
            missed_updates_.fetch_add(1);
        }
        previous_accepted_updates = accepted_updates;
        has_completed_cycle = true;

        next_update += update_period;
        auto now = std::chrono::steady_clock::now();
        if (now < next_update) {
            ap::waitForPeriodicRelease(next_update);
        } else {
            missed_updates_.fetch_add(1);
            next_update = now + update_period;
        }
    }
}

void ARINC429SensorInputAdapter::processReceivedWord(
    const std::string& interface_name,
    const ARINC429Word& word) {

    const auto received_at = std::chrono::steady_clock::now();
    const bool invalid_time = word.timestamp == ap::TimePoint{} || word.timestamp > received_at ||
                              word.timestamp < received_at - config_.stale_data_timeout;
    const bool invalid_normal_acceleration =
        isNormalAccelerationLabel(word.getLabel()) &&
        !ap::AircraftState::normalLoadInSensorRange(
            ap::arinc429_ins_gps_utils::decodeAcceleration(word.getData()));
    if (invalid_time || !isWordValid(word) || invalid_normal_acceleration) {
        const bool test_or_fault = word.getSSM() != static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION);
        const bool parity_error = !word.validateParity();
        if ((test_or_fault || invalid_normal_acceleration) &&
            !invalid_time && !parity_error) {
            processFEPMonitoringWord(interface_name, word, false);
            invalidateSensorComponentForInvalidWord(interface_name, word);
        }
        std::lock_guard<std::mutex> lock(stats_mutex_);
        const auto entry = label_statistics_.find(word.getLabel());
        if (entry != label_statistics_.end()) {
            if (invalid_time) entry->second.stale_data_events.fetch_add(1);
            if (test_or_fault) entry->second.ssm_failures.fetch_add(1);
            if (parity_error) entry->second.parity_errors.fetch_add(1);
        }
        return;
    }

    uint8_t label = word.getLabel();
    total_words_received_.fetch_add(1);

    processFEPMonitoringWord(interface_name, word, true);
    updateLabelStatistics(static_cast<ARINC429Label>(label), word);
    updateSensorDataFromWord(interface_name, word);
}

void ARINC429SensorInputAdapter::processFEPMonitoringWord(
    const std::string& interface_name, const ARINC429Word& word,
    bool source_valid) {
    std::shared_ptr<ap::FEPRedundantMonitoringChannels> monitoring;
    int channel_id = -1;
    {
        std::lock_guard<std::mutex> lock(fep_monitoring_mutex_);
        const auto channel = fep_monitoring_channels_.find(interface_name);
        if (channel == fep_monitoring_channels_.end()) {
            return;
        }
        channel_id = channel->second;
        monitoring = fep_monitoring_.lock();
    }
    if (!monitoring || channel_id < 0 ||
        static_cast<size_t>(channel_id) >= monitoring->getChannelCount()) {
        return;
    }

    ap::EnvelopeParameterType type;
    double value = 0.0;
    switch (word.getLabel()) {
        case static_cast<uint8_t>(ARINC429Label::COMPUTED_AIRSPEED):
            type = ap::EnvelopeParameterType::AIRSPEED;
            if (source_valid) value = arinc429_utils::decodeAirspeed(word);
            break;
        case static_cast<uint8_t>(ARINC429Label::ANGLE_OF_ATTACK):
            type = ap::EnvelopeParameterType::AOA;
            if (source_valid) value = arinc429_utils::decodeAngleOfAttack(word);
            break;
        case static_cast<uint8_t>(ARINC429Label::ROLL_ANGLE):
            type = ap::EnvelopeParameterType::BANK_ANGLE;
            if (source_valid) value = arinc429_utils::decodeAttitude(word);
            break;
        case static_cast<uint8_t>(ARINC429Label::PITCH_ANGLE):
            type = ap::EnvelopeParameterType::PITCH_ANGLE;
            if (source_valid) value = arinc429_utils::decodeAttitude(word);
            break;
        case ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL:
        case static_cast<uint8_t>(ARINC429Label::BODY_NORMAL_ACCEL):
            type = ap::EnvelopeParameterType::LOAD_FACTOR;
            if (source_valid) {
                value = ap::arinc429_ins_gps_utils::decodeAcceleration(word.getData());
            }
            break;
        default:
            return;
    }

    const StatusCode status = source_valid
        ? monitoring->updateChannelMeasurement(
              channel_id, type, value, word.timestamp, interface_name, true)
        : monitoring->invalidateChannelMeasurement(
              channel_id, type, word.timestamp, interface_name);
    if (status != StatusCode::OK && status != StatusCode::ERROR_SENSOR_FAILURE &&
        status != StatusCode::ERROR_INVALID_PARAMETER) {
        AP_LOG_WARNING(ap::Subsystem::ENVELOPE_PROTECTION,
                       "Direct FEP monitoring rejected ARINC source " + interface_name);
    }
}

void ARINC429SensorInputAdapter::invalidateSensorComponentForInvalidWord(
    const std::string& interface_name,
    const ARINC429Word& word) {
    const uint8_t label = word.getLabel();
    std::lock_guard<std::mutex> lock(sensor_data_mutex_);
    const auto source = source_sensor_data_.find(interface_name);
    if (source == source_sensor_data_.end()) {
        return;
    }

    SensorDataMapping& mapping = source->second;
    const auto invalidate = [&word](bool& available, ap::TimePoint& timestamp) {
        if (word.timestamp < timestamp) {
            return;
        }
        // A normal word must be strictly newer to restore this component.
        available = false;
        timestamp = word.timestamp;
    };
    if (ap::arinc429_gps_labels::isGPSPositionWordLabel(label)) {
        if (word.timestamp > mapping.gps_position_completion_timestamp &&
            word.timestamp >= mapping.gps_position_transaction.last_timestamp) {
            mapping.gps_position_transaction = {};
            if (mapping.high_precision_gps_position_valid) {
                clearHighPrecisionGPSPosition(mapping);
                mapping.gps_position_completion_timestamp = word.timestamp;
            }
        }
        return;
    }
    switch (label) {
        case static_cast<uint8_t>(ARINC429Label::PRESENT_POSITION_LATITUDE):
            if (mapping.gps_position_completion_timestamp == ap::TimePoint{} &&
                word.timestamp >= mapping.latitude_timestamp) {
                mapping.latitude_from_arinc = false;
                mapping.high_precision_gps_position_valid = false;
                mapping.sensor_data.gps_valid = false;
                mapping.sensor_data.state.position_ecef_valid = false;
                mapping.sensor_data.gps_horizontal_accuracy_valid = false;
            }
            break;
        case static_cast<uint8_t>(ARINC429Label::PRESENT_POSITION_LONGITUDE):
            if (mapping.gps_position_completion_timestamp == ap::TimePoint{} &&
                word.timestamp >= mapping.longitude_timestamp) {
                mapping.longitude_from_arinc = false;
                mapping.high_precision_gps_position_valid = false;
                mapping.sensor_data.gps_valid = false;
                mapping.sensor_data.state.position_ecef_valid = false;
                mapping.sensor_data.gps_horizontal_accuracy_valid = false;
            }
            break;
        case ap::arinc429_gps_labels::GPS_HPL:
            if (word.timestamp >= mapping.gps_horizontal_accuracy_timestamp) {
                mapping.gps_horizontal_accuracy_input_valid = false;
                mapping.sensor_data.gps_horizontal_accuracy_valid = false;
                mapping.gps_horizontal_accuracy_timestamp = word.timestamp;
            }
            break;
        case static_cast<uint8_t>(ARINC429Label::COMPUTED_AIRSPEED):
            // A test word neither replaces nor refreshes the last operational reading.
            if (word.getSSM() != static_cast<uint8_t>(ARINC429SSM::FUNCTIONAL_TEST) &&
                word.timestamp >= mapping.airspeed_timestamp) {
                invalidate(mapping.airspeed_from_arinc,
                           mapping.airspeed_timestamp);
                mapping.sensor_data.airspeed_valid = false;
            }
            break;
        case static_cast<uint8_t>(ARINC429Label::PITCH_RATE):
            invalidate(mapping.pitch_rate_from_arinc, mapping.pitch_rate_timestamp);
            break;
        case static_cast<uint8_t>(ARINC429Label::ROLL_RATE):
            invalidate(mapping.roll_rate_from_arinc, mapping.roll_rate_timestamp);
            break;
        case static_cast<uint8_t>(ARINC429Label::YAW_RATE):
            invalidate(mapping.yaw_rate_from_arinc, mapping.yaw_rate_timestamp);
            break;
        case ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL:
        case static_cast<uint8_t>(ARINC429Label::BODY_NORMAL_ACCEL):
            if (word.timestamp >= mapping.normal_acceleration_timestamp) {
                invalidate(mapping.normal_acceleration_from_arinc,
                           mapping.normal_acceleration_timestamp);
                mapping.sensor_data.state.normal_acceleration_valid = false;
                mapping.sensor_data.state.nz = 1.0;
                mapping.sensor_data.state.load_factor_g = 1.0;
            }
            break;
        case static_cast<uint8_t>(ARINC429Label::ANGLE_OF_ATTACK):
            invalidate(mapping.aoa_from_arinc, mapping.aoa_timestamp);
            mapping.sensor_data.aoa_valid = mapping.aoa_from_arinc;
            return;
        case static_cast<uint8_t>(ARINC429Label::MACH_NUMBER):
            invalidate(mapping.mach_from_arinc, mapping.mach_timestamp);
            return;
        case static_cast<uint8_t>(ARINC429Label::CONFIGURATION_STATUS):
            if (word.timestamp < mapping.configuration_timestamp) return;
            invalidate(mapping.configuration_from_arinc,
                       mapping.configuration_timestamp);
            mapping.sensor_data.state.aircraft_configuration_valid = false;
            mapping.sensor_data.state.aircraft_configuration_timestamp =
                mapping.configuration_timestamp;
            break;
        default:
            return;
    }

    mapping.rates_from_arinc = mapping.pitch_rate_from_arinc &&
                               mapping.roll_rate_from_arinc &&
                               mapping.yaw_rate_from_arinc;
    mapping.sensor_data.rates_valid = mapping.rates_from_arinc;
}

StatusCode ARINC429SensorInputAdapter::registerLabelHandlers(
    ARINC429Interface* interface,
    const std::string& interface_name) {

    auto handler_func = [this, interface_name](const ARINC429Word& word) {
        processReceivedWord(interface_name, word);
    };

    for (uint16_t label = 200; label <= 219; ++label) {
        ARINC429LabelHandler handler(handler_func, std::chrono::milliseconds{50}, true);
        handler.receive_failure_status =
            label == static_cast<uint16_t>(ARINC429Label::COMPUTED_AIRSPEED) ||
            label == static_cast<uint16_t>(ARINC429Label::ANGLE_OF_ATTACK);
        const StatusCode status = interface->registerLabelHandler(
            static_cast<ARINC429Label>(label), handler);
        if (status != StatusCode::OK) {
            return status;
        }
    }

    for (uint16_t label = 320; label <= 339; ++label) {
        ARINC429LabelHandler handler(handler_func, std::chrono::milliseconds{50}, true);
        const StatusCode status = interface->registerLabelHandler(
            static_cast<ARINC429Label>(label), handler);
        if (status != StatusCode::OK) {
            return status;
        }
    }

    for (uint16_t label = 100; label <= 119; ++label) {
        ARINC429LabelHandler handler(handler_func, std::chrono::milliseconds{100}, false);
        const StatusCode status = interface->registerLabelHandler(
            static_cast<ARINC429Label>(label), handler);
        if (status != StatusCode::OK) {
            return status;
        }
    }

    for (const uint8_t label : ap::arinc429_gps_labels::GPS_POSITION_WORD_LABELS) {
        const StatusCode status = interface->registerLabelHandler(
            static_cast<ARINC429Label>(label),
            ARINC429LabelHandler(
                handler_func,
                std::chrono::milliseconds(
                    ap::ARINC429INSGPSValidityRequirements::MAX_GPS_POSITION_AGE_MS),
                false));
        if (status != StatusCode::OK) {
            return status;
        }
    }

    ARINC429LabelHandler gps_hpl_handler(
        handler_func, std::chrono::milliseconds{200}, false);
    const StatusCode gps_hpl_status = interface->registerLabelHandler(
        static_cast<ARINC429Label>(ap::arinc429_gps_labels::GPS_HPL),
        gps_hpl_handler);
    if (gps_hpl_status != StatusCode::OK) {
        return gps_hpl_status;
    }

    constexpr std::array<uint8_t, 3> velocity_labels = {
        ap::arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY,
        ap::arinc429_ins_labels::INS_EAST_WEST_VELOCITY,
        ap::arinc429_ins_labels::INS_VERTICAL_VELOCITY};
    for (const uint8_t label : velocity_labels) {
        const StatusCode status = interface->registerLabelHandler(
            static_cast<ARINC429Label>(label),
            ARINC429LabelHandler(handler_func,
                                 std::chrono::milliseconds{20}, true));
        if (status != StatusCode::OK) {
            return status;
        }
    }

    if (config_.aircraft_configuration_status_format ==
        AircraftConfigurationStatusFormat::PROJECT_V1) {
        const StatusCode status = interface->registerLabelHandler(
            ARINC429Label::CONFIGURATION_STATUS,
            ARINC429LabelHandler(handler_func, config_.stale_data_timeout, true));
        if (status != StatusCode::OK) {
            return status;
        }
    }

    return StatusCode::OK;
}

void ARINC429SensorInputAdapter::unregisterLabelHandlers(
    ARINC429Interface* interface) {

    if (interface == nullptr) {
        return;
    }

    for (uint16_t label = 200; label <= 219; ++label) {
        interface->unregisterLabelHandler(static_cast<ARINC429Label>(label));
    }

    for (uint16_t label = 320; label <= 339; ++label) {
        interface->unregisterLabelHandler(static_cast<ARINC429Label>(label));
    }

    for (uint16_t label = 100; label <= 119; ++label) {
        interface->unregisterLabelHandler(static_cast<ARINC429Label>(label));
    }

    for (const uint8_t label : ap::arinc429_gps_labels::GPS_POSITION_WORD_LABELS) {
        interface->unregisterLabelHandler(static_cast<ARINC429Label>(label));
    }

    interface->unregisterLabelHandler(static_cast<ARINC429Label>(
        ap::arinc429_gps_labels::GPS_HPL));
    interface->unregisterLabelHandler(static_cast<ARINC429Label>(
        ap::arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY));
    interface->unregisterLabelHandler(static_cast<ARINC429Label>(
        ap::arinc429_ins_labels::INS_EAST_WEST_VELOCITY));
    interface->unregisterLabelHandler(static_cast<ARINC429Label>(
        ap::arinc429_ins_labels::INS_VERTICAL_VELOCITY));
    if (config_.aircraft_configuration_status_format ==
        AircraftConfigurationStatusFormat::PROJECT_V1) {
        interface->unregisterLabelHandler(ARINC429Label::CONFIGURATION_STATUS);
    }
}

void ARINC429SensorInputAdapter::updateLabelStatistics(
    ARINC429Label label,
    const ARINC429Word& word) {

    std::lock_guard<std::mutex> lock(stats_mutex_);

    auto it = label_statistics_.find(static_cast<uint8_t>(label));
    if (it == label_statistics_.end()) {
        return;
    }

    auto& stats = it->second;
    const auto now = word.timestamp;

    if (stats.words_received.load() > 0) {
        auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
            now - stats.last_reception);
        if (elapsed.count() > 0) {
            double rate = 1000000.0 / elapsed.count();
            stats.average_update_rate_hz = 0.9 * stats.average_update_rate_hz + 0.1 * rate;
            if (rate < stats.minimum_update_rate_hz || stats.minimum_update_rate_hz == 0.0) {
                stats.minimum_update_rate_hz = rate;
            }
            if (rate > stats.maximum_update_rate_hz) {
                stats.maximum_update_rate_hz = rate;
            }
        }
    }

    stats.words_received.fetch_add(1);
    stats.last_reception = std::max(stats.last_reception, now);
    stats.is_valid = true;
}

void ARINC429SensorInputAdapter::updateSensorDataFromWord(
    const std::string& interface_name,
    const ARINC429Word& word) {
    std::unique_lock<std::mutex> lock(sensor_data_mutex_);

    auto source_it = source_sensor_data_.find(interface_name);
    if (source_it == source_sensor_data_.end()) {
        return;
    }

    SensorDataMapping& current_sensor_data_ = source_it->second;

    uint8_t label = word.getLabel();
    const auto received_at = std::chrono::steady_clock::now();
    const auto now = word.timestamp;
    if (now == ap::TimePoint{} || now > received_at ||
        now < received_at - config_.stale_data_timeout) {
        return;
    }

    switch (label) {
        case static_cast<uint8_t>(ARINC429Label::COMPUTED_AIRSPEED): {
            if (now <= current_sensor_data_.airspeed_timestamp) return;
            ap::Knots airspeed = arinc429_utils::decodeAirspeed(word);
            current_sensor_data_.sensor_data.state.airspeed = airspeed;
            current_sensor_data_.sensor_data.airspeed_knots = airspeed;
            current_sensor_data_.sensor_data.airspeed_valid = true;
            current_sensor_data_.airspeed_from_arinc = true;
            current_sensor_data_.airspeed_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::BAROMETRIC_ALTITUDE): {
            if (now <= current_sensor_data_.altitude_timestamp) return;
            ap::Feet altitude = arinc429_utils::decodeAltitude(word);
            current_sensor_data_.sensor_data.state.altitude = altitude;
            current_sensor_data_.sensor_data.altitude_ft = altitude;
            current_sensor_data_.sensor_data.altitude_valid = true;
            current_sensor_data_.altitude_from_arinc = true;
            current_sensor_data_.altitude_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::PITCH_ANGLE): {
            if (now <= current_sensor_data_.pitch_timestamp) return;
            ap::Degrees pitch = arinc429_utils::decodeAttitude(word);
            current_sensor_data_.sensor_data.state.attitude.pitch = pitch;
            current_sensor_data_.sensor_data.attitude.pitch = pitch;
            current_sensor_data_.sensor_data.attitude_valid = true;
            current_sensor_data_.pitch_from_arinc = true;
            current_sensor_data_.attitude_from_arinc = true;
            current_sensor_data_.pitch_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::ROLL_ANGLE): {
            if (now <= current_sensor_data_.roll_timestamp) return;
            ap::Degrees roll = arinc429_utils::decodeAttitude(word);
            current_sensor_data_.sensor_data.state.attitude.roll = roll;
            current_sensor_data_.sensor_data.attitude.roll = roll;
            current_sensor_data_.sensor_data.attitude_valid = true;
            current_sensor_data_.roll_from_arinc = true;
            current_sensor_data_.roll_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::MAGNETIC_HEADING):
        case static_cast<uint8_t>(ARINC429Label::TRUE_HEADING): {
            if (now <= current_sensor_data_.heading_timestamp) return;
            ap::Degrees heading = arinc429_utils::decodeAttitude(word);
            current_sensor_data_.sensor_data.state.attitude.yaw = heading;
            current_sensor_data_.sensor_data.state.heading = heading;
            current_sensor_data_.sensor_data.attitude.yaw = heading;
            current_sensor_data_.heading_from_arinc = true;
            current_sensor_data_.heading_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::ANGLE_OF_ATTACK): {
            if (now <= current_sensor_data_.aoa_timestamp) return;
            ap::Degrees aoa = arinc429_utils::decodeAngleOfAttack(word);
            current_sensor_data_.sensor_data.state.angle_of_attack = aoa;
            current_sensor_data_.sensor_data.aoa_deg = aoa;
            current_sensor_data_.sensor_data.aoa_valid = true;
            current_sensor_data_.aoa_from_arinc = true;
            current_sensor_data_.aoa_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::VERTICAL_SPEED): {
            if (now <= current_sensor_data_.vertical_speed_timestamp) return;
            ap::FeetPerMinute vs = arinc429_utils::decodeVerticalSpeed(word);
            current_sensor_data_.sensor_data.state.vertical_speed = vs;
            current_sensor_data_.vertical_speed_from_arinc = true;
            current_sensor_data_.vertical_speed_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::PITCH_RATE): {
            if (now <= current_sensor_data_.pitch_rate_timestamp) return;
            float rate = ARINC429Interface::decodeARINC429ToFloat(word.getData(), 1.0f);
            current_sensor_data_.sensor_data.state.pitch_rate = rate;
            current_sensor_data_.pitch_rate_from_arinc = true;
            current_sensor_data_.pitch_rate_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::ROLL_RATE): {
            if (now <= current_sensor_data_.roll_rate_timestamp) return;
            float rate = ARINC429Interface::decodeARINC429ToFloat(word.getData(), 1.0f);
            current_sensor_data_.sensor_data.state.roll_rate = rate;
            current_sensor_data_.roll_rate_from_arinc = true;
            current_sensor_data_.roll_rate_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::YAW_RATE): {
            if (now <= current_sensor_data_.yaw_rate_timestamp) return;
            float rate = ARINC429Interface::decodeARINC429ToFloat(word.getData(), 1.0f);
            current_sensor_data_.sensor_data.state.yaw_rate = rate;
            current_sensor_data_.yaw_rate_from_arinc = true;
            current_sensor_data_.yaw_rate_timestamp = now;
            break;
        }

        case ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL:
        case static_cast<uint8_t>(ARINC429Label::BODY_NORMAL_ACCEL): {
            if (now <= current_sensor_data_.normal_acceleration_timestamp) return;
            const double normal_acceleration_g =
                ap::arinc429_ins_gps_utils::decodeAcceleration(word.getData());
            current_sensor_data_.sensor_data.state.nz = normal_acceleration_g;
            current_sensor_data_.sensor_data.state.load_factor_g = normal_acceleration_g;
            current_sensor_data_.sensor_data.state.normal_acceleration_valid = true;
            current_sensor_data_.normal_acceleration_from_arinc = true;
            current_sensor_data_.normal_acceleration_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::GROUND_SPEED): {
            if (now <= current_sensor_data_.ground_speed_timestamp) return;
            float gs = ARINC429Interface::decodeARINC429ToFloat(word.getData(), 1.0f);
            current_sensor_data_.sensor_data.state.ground_speed = gs;
            current_sensor_data_.ground_speed_from_arinc = true;
            current_sensor_data_.ground_speed_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::PRESENT_POSITION_LATITUDE): {
            if (current_sensor_data_.gps_position_completion_timestamp != ap::TimePoint{}) return;
            if (now <= current_sensor_data_.latitude_timestamp) return;
            const double latitude = ARINC429Interface::decodeARINC429ToFloat(
                word.getData(), 1000.0f);
            if (std::isfinite(latitude) && std::abs(latitude) <= 90.0) {
                current_sensor_data_.sensor_data.state.position.latitude = latitude;
                current_sensor_data_.sensor_data.gps_latitude_deg = latitude;
                current_sensor_data_.latitude_from_arinc = true;
                current_sensor_data_.latitude_timestamp = now;
                current_sensor_data_.high_precision_gps_position_valid = false;
                current_sensor_data_.sensor_data.gps_horizontal_accuracy_valid = false;
            }
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::PRESENT_POSITION_LONGITUDE): {
            if (current_sensor_data_.gps_position_completion_timestamp != ap::TimePoint{}) return;
            if (now <= current_sensor_data_.longitude_timestamp) return;
            const double longitude = ARINC429Interface::decodeARINC429ToFloat(
                word.getData(), 1000.0f);
            if (std::isfinite(longitude) && std::abs(longitude) <= 180.0) {
                current_sensor_data_.sensor_data.state.position.longitude = longitude;
                current_sensor_data_.sensor_data.gps_longitude_deg = longitude;
                current_sensor_data_.longitude_from_arinc = true;
                current_sensor_data_.longitude_timestamp = now;
                current_sensor_data_.high_precision_gps_position_valid = false;
                current_sensor_data_.sensor_data.gps_horizontal_accuracy_valid = false;
            }
            break;
        }

        case ap::arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY: {
            if (now <= current_sensor_data_.north_velocity_timestamp) return;
            const double velocity_kts = ARINC429Interface::decodeARINC429ToFloat(
                word.getData(),
                static_cast<float>(1.0 /
                    ap::ARINC429INSGPSScaling::VELOCITY_COMPONENT_SCALE_KTS));
            current_sensor_data_.sensor_data.state.velocity_x =
                velocity_kts * METERS_PER_SECOND_PER_KNOT;
            current_sensor_data_.north_velocity_from_arinc = true;
            current_sensor_data_.north_velocity_timestamp = now;
            break;
        }

        case ap::arinc429_ins_labels::INS_EAST_WEST_VELOCITY: {
            if (now <= current_sensor_data_.east_velocity_timestamp) return;
            const double velocity_kts = ARINC429Interface::decodeARINC429ToFloat(
                word.getData(),
                static_cast<float>(1.0 /
                    ap::ARINC429INSGPSScaling::VELOCITY_COMPONENT_SCALE_KTS));
            current_sensor_data_.sensor_data.state.velocity_y =
                velocity_kts * METERS_PER_SECOND_PER_KNOT;
            current_sensor_data_.east_velocity_from_arinc = true;
            current_sensor_data_.east_velocity_timestamp = now;
            break;
        }

        case ap::arinc429_ins_labels::INS_VERTICAL_VELOCITY: {
            if (now <= current_sensor_data_.down_velocity_timestamp) return;
            const double vertical_speed_fpm =
                ARINC429Interface::decodeARINC429ToFloat(word.getData(), 1.0f);
            current_sensor_data_.sensor_data.state.velocity_z =
                -vertical_speed_fpm * METERS_PER_SECOND_PER_FOOT_PER_MINUTE;
            if (now > current_sensor_data_.vertical_speed_timestamp) {
                current_sensor_data_.sensor_data.state.vertical_speed = vertical_speed_fpm;
                current_sensor_data_.vertical_speed_from_arinc = true;
                current_sensor_data_.vertical_speed_timestamp = now;
            }
            current_sensor_data_.down_velocity_from_arinc = true;
            current_sensor_data_.down_velocity_timestamp = now;
            break;
        }

        case ap::arinc429_gps_labels::GPS_HPL: {
            if (now <= current_sensor_data_.gps_horizontal_accuracy_timestamp) return;
            ap::ARINC429GPSWord gps_word;
            gps_word.raw_word = word.raw_word;
            gps_word.timestamp = word.timestamp;
            const double horizontal_protection_level_m =
                gps_word.getHorizontalProtectionLevelM();
            const bool normal_operation =
                word.getSSM() == static_cast<uint8_t>(
                    ARINC429SSM::NORMAL_OPERATION);
            const bool valid_accuracy = normal_operation &&
                std::isfinite(horizontal_protection_level_m) &&
                horizontal_protection_level_m >= 0.0;
            current_sensor_data_.gps_horizontal_accuracy_input_valid = valid_accuracy;
            current_sensor_data_.gps_horizontal_accuracy_sdi = word.getSDI();
            current_sensor_data_.sensor_data.gps_horizontal_accuracy_meters =
                valid_accuracy ? horizontal_protection_level_m : 0.0;
            current_sensor_data_.gps_horizontal_accuracy_timestamp = now;
            updateHighPrecisionGPSAccuracyValidity(
                current_sensor_data_, received_at, config_.stale_data_timeout);
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::MACH_NUMBER): {
            if (now <= current_sensor_data_.mach_timestamp) return;
            const double mach = ap::arinc429_air_data_utils::decodeMach(word.getData());
            current_sensor_data_.mach_from_arinc =
                mach >= ap::ARINC429AirDataValidityRequirements::MIN_MACH &&
                mach <= ap::ARINC429AirDataValidityRequirements::MAX_MACH;
            if (current_sensor_data_.mach_from_arinc) {
                current_sensor_data_.sensor_data.state.mach_number = mach;
            }
            current_sensor_data_.mach_timestamp = now;
            break;
        }

        case static_cast<uint8_t>(ARINC429Label::CONFIGURATION_STATUS): {
            if (config_.aircraft_configuration_status_format !=
                    AircraftConfigurationStatusFormat::PROJECT_V1 ||
                now <= current_sensor_data_.configuration_timestamp) return;
            Configuration::ConfigurationStatus configuration;
            const bool valid = Configuration::ProjectV1::decode(word.getData(), configuration);
            current_sensor_data_.configuration_from_arinc = valid;
            current_sensor_data_.configuration_timestamp = now;
            auto& state = current_sensor_data_.sensor_data.state;
            state.aircraft_configuration_required = true;
            state.aircraft_configuration_valid = valid;
            state.aircraft_configuration_timestamp = now;
            if (!valid) return;
            state.flap_position_deg = configuration.flap_position_deg;
            state.flaps_extended = configuration.flap_position_deg > 0.0;
            state.slat_position_deg = configuration.slat_position_deg;
            state.gear_extended = configuration.gear_extended;
            state.gear_down = configuration.gear_down_locked;
            state.gear_in_transit = configuration.gear_in_transit;
            break;
        }

        default:
            if (!Labels::isGPSPositionWordLabel(label) ||
                !processGPSPositionTransactionWord(
                    current_sensor_data_, word, received_at, config_.stale_data_timeout)) {
                return;
            }
            break;
    }

    current_sensor_data_.attitude_from_arinc =
        current_sensor_data_.pitch_from_arinc && current_sensor_data_.roll_from_arinc &&
        current_sensor_data_.heading_from_arinc;
    current_sensor_data_.sensor_data.attitude_valid =
        current_sensor_data_.attitude_from_arinc;
    current_sensor_data_.rates_from_arinc =
        current_sensor_data_.pitch_rate_from_arinc &&
        current_sensor_data_.roll_rate_from_arinc &&
        current_sensor_data_.yaw_rate_from_arinc;
    current_sensor_data_.sensor_data.rates_valid =
        current_sensor_data_.rates_from_arinc;
    if (current_sensor_data_.latitude_from_arinc &&
        current_sensor_data_.longitude_from_arinc) {
        updateEcefPosition(current_sensor_data_.sensor_data);
    }
    updateInertialVelocityValidity(current_sensor_data_.sensor_data, current_sensor_data_,
                                   received_at, config_.stale_data_timeout);
    current_sensor_data_.mapping_timestamp = std::max(current_sensor_data_.mapping_timestamp, now);
    current_sensor_data_.sensor_data.timestamp = current_sensor_data_.mapping_timestamp;
    current_sensor_data_.sensor_data.state.timestamp = current_sensor_data_.mapping_timestamp;

    using SourceType = ap::SensorInterface::SensorSourceType;
    const auto& sample = current_sensor_data_;
    SourceType type;
    std::pair<ap::TimePoint, ap::TimePoint> interval;
    switch (label) {
        case static_cast<uint8_t>(ARINC429Label::COMPUTED_AIRSPEED):
        case static_cast<uint8_t>(ARINC429Label::BAROMETRIC_ALTITUDE):
            type = SourceType::AIR_DATA;
            interval = std::minmax({sample.airspeed_timestamp, sample.altitude_timestamp});
            break;
        case static_cast<uint8_t>(ARINC429Label::PITCH_ANGLE):
        case static_cast<uint8_t>(ARINC429Label::ROLL_ANGLE):
        case static_cast<uint8_t>(ARINC429Label::MAGNETIC_HEADING):
        case static_cast<uint8_t>(ARINC429Label::TRUE_HEADING):
        case static_cast<uint8_t>(ARINC429Label::PITCH_RATE):
        case static_cast<uint8_t>(ARINC429Label::ROLL_RATE):
        case static_cast<uint8_t>(ARINC429Label::YAW_RATE):
            type = SourceType::INERTIAL;
            interval = std::minmax({sample.pitch_timestamp, sample.roll_timestamp, sample.heading_timestamp,
                                    sample.pitch_rate_timestamp, sample.roll_rate_timestamp,
                                    sample.yaw_rate_timestamp});
            break;
        case ap::arinc429_ins_labels::INS_BODY_NORMAL_ACCEL:
        case static_cast<uint8_t>(ARINC429Label::BODY_NORMAL_ACCEL):
            type = SourceType::INERTIAL;
            interval = {sample.normal_acceleration_timestamp,
                        sample.normal_acceleration_timestamp};
            break;
        case static_cast<uint8_t>(ARINC429Label::ANGLE_OF_ATTACK):
            type = SourceType::ANGLE_OF_ATTACK;
            interval = {sample.aoa_timestamp, sample.aoa_timestamp};
            break;
        case static_cast<uint8_t>(ARINC429Label::PRESENT_POSITION_LATITUDE):
        case static_cast<uint8_t>(ARINC429Label::PRESENT_POSITION_LONGITUDE):
        case Labels::GPS_POSITION_LONGITUDE_FINE:
            type = SourceType::POSITION;
            interval = std::minmax({sample.latitude_timestamp, sample.longitude_timestamp});
            break;
        default:
            return;
    }
    if (interval.first == ap::TimePoint{} || received_at - interval.first > config_.stale_data_timeout) {
        return;
    }
    lock.unlock();
    std::shared_ptr<ap::SensorInterface> sensor_interface;
    {
        std::lock_guard<std::mutex> connection_lock(sensor_interface_mutex_);
        sensor_interface = sensor_interface_.lock();
    }
    if (sensor_interface) {
        sensor_interface->recordBusSensorTiming(interface_name, type, interval.first, interval.second, received_at);
    }
}

ARINC429SensorInputAdapter::SensorDataMapping
ARINC429SensorInputAdapter::selectAuthoritativeSensorMappingLocked(
    const std::vector<std::string>& rejected_sources) const {
    const auto now = std::chrono::steady_clock::now();
    const auto zero_time = std::chrono::steady_clock::time_point{};
    const auto is_fresh_sample = [now, this](
                                     std::chrono::steady_clock::time_point timestamp) {
        return ap::isSensorSampleFresh(timestamp, now, config_.stale_data_timeout);
    };
    std::vector<std::pair<std::string, const SensorDataMapping*>> sources;
    sources.reserve(source_sensor_data_.size());

    for (const auto& entry : source_sensor_data_) {
        const SensorDataMapping& source = entry.second;
        if (!ap::isSensorSampleFresh(source.mapping_timestamp, now,
                                     config_.stale_data_timeout) ||
            std::find(rejected_sources.begin(), rejected_sources.end(), entry.first) !=
                rejected_sources.end()) {
            continue;
        }
        sources.emplace_back(entry.first, &source);
    }
    std::sort(sources.begin(), sources.end(),
              [this](const auto& first, const auto& second) {
                  const auto rank = [this](const std::string& source_id) {
                      const auto priority = std::find(
                          config_.authoritative_source_priority.begin(),
                          config_.authoritative_source_priority.end(),
                          source_id);
                      return priority == config_.authoritative_source_priority.end()
                          ? config_.authoritative_source_priority.size()
                          : static_cast<size_t>(std::distance(
                                config_.authoritative_source_priority.begin(), priority));
                  };
                  const size_t first_rank = rank(first.first);
                  const size_t second_rank = rank(second.first);
                  if (first_rank != second_rank) {
                      return first_rank < second_rank;
                  }
                  const double first_quality = ap::clampSensorQuality(
                      first.second->sensor_data.signalQuality);
                  const double second_quality = ap::clampSensorQuality(
                      second.second->sensor_data.signalQuality);
                  if (first_quality != second_quality) {
                      return first_quality > second_quality;
                  }
                  if (first.second->mapping_timestamp != second.second->mapping_timestamp) {
                      return first.second->mapping_timestamp > second.second->mapping_timestamp;
                  }
                  return first.first < second.first;
              });

    SensorDataMapping selected;
    SensorData& data = selected.sensor_data;
    data.state.normal_acceleration_valid = false;
    data.timestamp = zero_time;
    data.state.timestamp = zero_time;
    data.origin = ap::SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    data.state.origin = ap::SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    data.fusion_metadata.origin = ap::SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    data.signalQuality = 1.0;

    const auto record_source = [&](const auto& source,
                                   std::chrono::steady_clock::time_point timestamp) {
        const auto& source_id = source.first;
        const SensorData& source_data = source.second->sensor_data;
        ap::addSensorSourceQuality(data.fusion_metadata, source_id,
                                   source_data.signalQuality, true);
        data.signalQuality = std::min(
            data.signalQuality,
            ap::clampSensorQuality(source_data.signalQuality));
        data.noiseLevel = std::max(
            data.noiseLevel,
            std::isfinite(source_data.noiseLevel)
                ? std::max(0.0, source_data.noiseLevel)
                : 0.0);
        if (data.timestamp == zero_time || timestamp < data.timestamp) {
            data.timestamp = timestamp;
        }
    };

    const auto choose_value = [&](const auto& is_available,
                                  const auto& read_value,
                                  const auto& write_value,
                                  double minimum,
                                  double maximum,
                                  const auto& read_timestamp) {
        for (const auto& source : sources) {
            const auto timestamp = read_timestamp(*source.second);
            if (!is_available(*source.second) || !is_fresh_sample(timestamp)) {
                continue;
            }
            const double value = read_value(*source.second);
            if (!std::isfinite(value) || value < minimum || value > maximum ||
                ap::clampSensorQuality(source.second->sensor_data.signalQuality) <= 0.0) {
                continue;
            }
            write_value(value);
            record_source(source, timestamp);
            return true;
        }
        return false;
    };

    data.airspeed_valid = choose_value(
        [](const SensorDataMapping& source) {
            return source.airspeed_from_arinc && source.sensor_data.airspeed_valid;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.airspeed;
        },
        [&data](double value) {
            data.state.airspeed = value;
            data.airspeed_knots = value;
        },
        0.0, 1000.0,
        [](const SensorDataMapping& source) {
            return source.airspeed_timestamp;
        });
    data.altitude_valid = choose_value(
        [](const SensorDataMapping& source) {
            return source.altitude_from_arinc && source.sensor_data.altitude_valid;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.altitude;
        },
        [&data](double value) {
            data.state.altitude = value;
            data.altitude_ft = value;
        },
        -2000.0, 70000.0,
        [](const SensorDataMapping& source) {
            return source.altitude_timestamp;
        });
    const bool pitch_valid = choose_value(
        [](const SensorDataMapping& source) {
            return source.pitch_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.attitude.pitch;
        },
        [&data](double value) {
            data.state.attitude.pitch = value;
            data.attitude.pitch = value;
        },
        -180.0, 180.0,
        [](const SensorDataMapping& source) {
            return source.pitch_timestamp;
        });
    const bool roll_valid = choose_value(
        [](const SensorDataMapping& source) {
            return source.roll_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.attitude.roll;
        },
        [&data](double value) {
            data.state.attitude.roll = value;
            data.attitude.roll = value;
        },
        -180.0, 180.0,
        [](const SensorDataMapping& source) {
            return source.roll_timestamp;
        });
    const bool heading_valid = choose_value(
        [](const SensorDataMapping& source) {
            return source.heading_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.heading;
        },
        [&data](double value) {
            double heading = std::fmod(value, 360.0);
            if (heading < 0.0) {
                heading += 360.0;
            }
            data.state.heading = heading;
            data.state.attitude.yaw = heading;
            data.attitude.yaw = heading;
        },
        -360000.0, 360000.0,
        [](const SensorDataMapping& source) {
            return source.heading_timestamp;
        });
    data.attitude_valid = pitch_valid && roll_valid && heading_valid;
    selected.attitude_from_arinc = data.attitude_valid;
    selected.pitch_from_arinc = pitch_valid;
    selected.roll_from_arinc = roll_valid;
    selected.heading_from_arinc = heading_valid;

    data.aoa_valid = choose_value(
        [](const SensorDataMapping& source) {
            return source.aoa_from_arinc && source.sensor_data.aoa_valid;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.angle_of_attack;
        },
        [&data](double value) {
            data.state.angle_of_attack = value;
            data.aoa_deg = value;
        },
        -45.0, 60.0,
        [](const SensorDataMapping& source) {
            return source.aoa_timestamp;
        });
    selected.aoa_from_arinc = data.aoa_valid;

    for (const auto& source : sources) {
        const SensorDataMapping& candidate = *source.second;
        const auto rate_timestamp = std::min({
            candidate.pitch_rate_timestamp,
            candidate.roll_rate_timestamp,
            candidate.yaw_rate_timestamp});
        if (!candidate.rates_from_arinc || !candidate.sensor_data.rates_valid ||
            !is_fresh_sample(candidate.pitch_rate_timestamp) ||
            !is_fresh_sample(candidate.roll_rate_timestamp) ||
            !is_fresh_sample(candidate.yaw_rate_timestamp) ||
            !std::isfinite(candidate.sensor_data.state.pitch_rate) ||
            !std::isfinite(candidate.sensor_data.state.roll_rate) ||
            !std::isfinite(candidate.sensor_data.state.yaw_rate) ||
            std::abs(candidate.sensor_data.state.pitch_rate) > 1000.0 ||
            std::abs(candidate.sensor_data.state.roll_rate) > 1000.0 ||
            std::abs(candidate.sensor_data.state.yaw_rate) > 1000.0 ||
            ap::clampSensorQuality(candidate.sensor_data.signalQuality) <= 0.0) {
            continue;
        }
        data.state.pitch_rate = candidate.sensor_data.state.pitch_rate;
        data.state.roll_rate = candidate.sensor_data.state.roll_rate;
        data.state.yaw_rate = candidate.sensor_data.state.yaw_rate;
        record_source(source, rate_timestamp);
        data.rates_valid = true;
        break;
    }
    selected.rates_from_arinc = data.rates_valid;
    selected.pitch_rate_from_arinc = data.rates_valid;
    selected.roll_rate_from_arinc = data.rates_valid;
    selected.yaw_rate_from_arinc = data.rates_valid;

    // A track requires a pair measured by the same sensor. Prefer a full
    // vector to a horizontal pair and never borrow a component from another bus.
    for (bool require_down : {true, false}) {
        for (const auto& source : sources) {
            const auto& candidate = *source.second;
            if (!hasHorizontalVelocity(candidate, now, config_.stale_data_timeout) ||
                (require_down && !hasDownVelocity(candidate, now, config_.stale_data_timeout)) ||
                ap::clampSensorQuality(candidate.sensor_data.signalQuality) <= 0.0) {
                continue;
            }
            data.state.velocity_x = candidate.sensor_data.state.velocity_x;
            data.state.velocity_y = candidate.sensor_data.state.velocity_y;
            data.state.track_valid = ap::sensor_coordinates::groundTrackDegrees(
                data.state.velocity_x, data.state.velocity_y, data.state.track);
            selected.north_velocity_from_arinc = selected.east_velocity_from_arinc = true;
            record_source(source, std::min(candidate.north_velocity_timestamp,
                                           candidate.east_velocity_timestamp));
            if (require_down) {
                data.state.velocity_z = candidate.sensor_data.state.velocity_z;
                data.inertial_velocity_valid = selected.down_velocity_from_arinc = true;
                record_source(source, candidate.down_velocity_timestamp);
            }
            break;
        }
        if (selected.north_velocity_from_arinc) break;
    }

    selected.vertical_speed_from_arinc = choose_value(
        [](const SensorDataMapping& source) {
            return source.vertical_speed_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.vertical_speed;
        },
        [&data](double value) {
            data.state.vertical_speed = value;
        },
        -10000.0, 10000.0,
        [](const SensorDataMapping& source) {
            return source.vertical_speed_timestamp;
        });
    selected.ground_speed_from_arinc = choose_value(
        [](const SensorDataMapping& source) {
            return source.ground_speed_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.ground_speed;
        },
        [&data](double value) {
            data.state.ground_speed = value;
        },
        0.0, 1000.0,
        [](const SensorDataMapping& source) {
            return source.ground_speed_timestamp;
        });
    selected.latitude_from_arinc = choose_value(
        [](const SensorDataMapping& source) {
            return source.latitude_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.position.latitude;
        },
        [&data](double value) {
            data.state.position.latitude = value;
            data.gps_latitude_deg = value;
        },
        -90.0, 90.0,
        [](const SensorDataMapping& source) {
            return source.latitude_timestamp;
        });
    selected.longitude_from_arinc = choose_value(
        [](const SensorDataMapping& source) {
            return source.longitude_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.position.longitude;
        },
        [&data](double value) {
            data.state.position.longitude = value;
            data.gps_longitude_deg = value;
        },
        -180.0, 180.0,
        [](const SensorDataMapping& source) {
            return source.longitude_timestamp;
        });
    data.gps_valid = selected.latitude_from_arinc && selected.longitude_from_arinc;
    if (data.gps_valid) {
        updateEcefPosition(data);
    }
    selected.mach_from_arinc = choose_value(
        [](const SensorDataMapping& source) {
            return source.mach_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.mach_number;
        },
        [&data](double value) {
            data.state.mach_number = value;
        },
        0.0, 10.0,
        [](const SensorDataMapping& source) {
            return source.mach_timestamp;
        });

    selected.mapping_timestamp = data.timestamp;
    data.state.timestamp = data.timestamp;
    data.state.sensor_degradation = 1.0 - data.signalQuality;
    data.fusion_metadata.valid = !data.fusion_metadata.contributing_sources.empty();
    data.fusion_metadata.quality_factor = data.signalQuality;
    data.fusion_metadata.confidence = data.signalQuality;
    data.fusion_metadata.fusion_time = data.timestamp;
    data.fusion_metadata.degraded = data.signalQuality < 1.0;
    return selected;
}

ARINC429SensorInputAdapter::SensorDataMapping
ARINC429SensorInputAdapter::fuseSensorMappingsLocked(
    const std::vector<std::string>& source_ids,
    std::chrono::milliseconds freshness_timeout) const {
    const auto now = std::chrono::steady_clock::now();
    const auto zero_time = std::chrono::steady_clock::time_point{};
    const auto effective_timeout =
        std::min(config_.stale_data_timeout, freshness_timeout);
    const auto is_fresh_sample = [now, effective_timeout](
                                     std::chrono::steady_clock::time_point timestamp) {
        return ap::isSensorSampleFresh(timestamp, now, effective_timeout);
    };
    std::vector<const SensorDataMapping*> active_sources;
    active_sources.reserve(source_sensor_data_.size());
    std::unordered_map<const SensorDataMapping*, std::string> source_names;
    source_names.reserve(source_sensor_data_.size());

    for (const auto& entry : source_sensor_data_) {
        if (!source_ids.empty() &&
            std::find(source_ids.begin(), source_ids.end(), entry.first) ==
                source_ids.end()) {
            continue;
        }
        const SensorDataMapping& source = entry.second;
        const bool has_data = source.airspeed_from_arinc ||
                              source.altitude_from_arinc ||
                              source.attitude_from_arinc ||
                              source.pitch_from_arinc ||
                              source.roll_from_arinc ||
                              source.aoa_from_arinc ||
                              source.rates_from_arinc ||
                              source.normal_acceleration_from_arinc ||
                              source.vertical_speed_from_arinc ||
                              source.heading_from_arinc ||
                              source.ground_speed_from_arinc ||
                              source.latitude_from_arinc ||
                              source.longitude_from_arinc ||
                              source.north_velocity_from_arinc ||
                              source.east_velocity_from_arinc ||
                              source.down_velocity_from_arinc ||
                              source.sensor_data.gps_horizontal_accuracy_valid ||
                              source.mach_from_arinc ||
                              source.configuration_from_arinc;
        const bool is_fresh = is_fresh_sample(source.mapping_timestamp);
        if (has_data && is_fresh) {
            active_sources.push_back(&source);
            source_names.emplace(&source, entry.first);
        }
    }

    std::sort(active_sources.begin(), active_sources.end(),
              [&source_names](const SensorDataMapping* first,
                              const SensorDataMapping* second) {
                  return source_names.at(first) < source_names.at(second);
              });

    SensorDataMapping fused;
    fused.sensor_data.state.normal_acceleration_valid = false;
    fused.sensor_data.state.aircraft_configuration_required =
        config_.aircraft_configuration_status_format ==
            AircraftConfigurationStatusFormat::PROJECT_V1;
    auto& aoa_status = fused.sensor_data.state.sensor_status;
    const auto aoa_channels = aoa_status.physicalAoAChannels();
    for (const auto& channel : aoa_channels) {
        channel.clear();
    }
    aoa_status.aoa_degraded = true;
    aoa_status.updateAggregateStatus();
    if (active_sources.empty()) {
        return fused;
    }

    struct FusionValue {
        double value{0.0};
        bool valid{false};
        bool discrepancy{false};
        ap::TimePoint latest_acquisition{};
        ap::TimePoint first_acquisition{};
        size_t count{0};
        double confidence{0.0};
        double quality_factor{0.0};
        double uncertainty{0.0};
        bool degraded{false};
        bool unresolved_disagreement{false};
        std::string source_id;
        std::vector<std::string> contributing_sources;
        std::vector<std::string> rejected_sources;
        std::vector<ap::SensorSourceQuality> source_quality;
    };

    const auto sensor_quality = [](const SensorData& source) {
        if (!std::isfinite(source.signalQuality)) {
            return 0.0;
        }
        return std::max(0.0, std::min(1.0, source.signalQuality));
    };

    const auto make_measurement = [&](const SensorDataMapping* source,
                                      const char* field_name,
                                      double value,
                                      bool valid,
                                      std::chrono::steady_clock::time_point timestamp) {
        ap::SensorMeasurement measurement;
        measurement.sensor_id = source_names.at(source) + "." + field_name;
        measurement.value = value;
        measurement.uncertainty =
            std::isfinite(source->sensor_data.noiseLevel) &&
                    source->sensor_data.noiseLevel >= 0.0
                ? source->sensor_data.noiseLevel
                : 0.0;
        measurement.timestamp = timestamp;
        measurement.quality_factor = sensor_quality(source->sensor_data);
        measurement.is_valid = valid && is_fresh_sample(timestamp) &&
                               std::isfinite(value);
        if (!measurement.is_valid) {
            measurement.health = ap::SensorHealth::FAILED;
        } else if (measurement.quality_factor >= 0.8) {
            measurement.health = ap::SensorHealth::HEALTHY;
        } else if (measurement.quality_factor >= 0.5) {
            measurement.health = ap::SensorHealth::DEGRADED;
        } else {
            measurement.health = ap::SensorHealth::QUESTIONABLE;
        }
        return measurement;
    };

    const auto finalize_fusion = [&](const std::vector<ap::SensorMeasurement>& measurements,
                                     double tolerance) {
        FusionValue result;
        std::vector<double> valid_values;
        valid_values.reserve(measurements.size());
        for (const auto& measurement : measurements) {
            if (measurement.is_valid &&
                measurement.health != ap::SensorHealth::FAILED &&
                std::isfinite(measurement.value)) {
                valid_values.push_back(measurement.value);
            }
        }
        if (valid_values.empty()) {
            return result;
        }

        result.count = valid_values.size();
        result.valid = true;
        result.quality_factor = 1.0;
        for (const auto& measurement : measurements) {
            if (measurement.is_valid &&
                measurement.health != ap::SensorHealth::FAILED &&
                std::isfinite(measurement.value)) {
                result.quality_factor = std::min(
                    result.quality_factor,
                    ap::clampSensorQuality(measurement.quality_factor));
                result.uncertainty = std::max(
                    result.uncertainty,
                    std::isfinite(measurement.uncertainty)
                        ? std::max(0.0, measurement.uncertainty)
                        : 0.0);
            }
        }

        const auto record_source = [&](const std::string& measurement_id,
                                       bool valid) {
            const std::string source_id =
                ap::sourceIdFromMeasurementId(measurement_id);
            if (source_id.empty()) {
                return;
            }
            const auto measurement = std::find_if(
                measurements.begin(), measurements.end(),
                [&measurement_id](const ap::SensorMeasurement& value) {
                    return value.sensor_id == measurement_id;
                });
            const double quality_factor = measurement == measurements.end()
                ? (valid ? 1.0 : 0.0)
                : measurement->quality_factor;
            if (valid) {
                if (measurement != measurements.end()) {
                    result.latest_acquisition = std::max(result.latest_acquisition,
                                                         measurement->timestamp);
                    if (result.first_acquisition == ap::TimePoint{} ||
                        measurement->timestamp < result.first_acquisition) {
                        result.first_acquisition = measurement->timestamp;
                    }
                }
                ap::appendUniqueSensorSource(result.contributing_sources,
                                              source_id);
                if (result.source_id.empty()) {
                    result.source_id = source_id;
                }
            }
            auto existing = std::find_if(
                result.source_quality.begin(), result.source_quality.end(),
                [&source_id](const ap::SensorSourceQuality& value) {
                    return value.source_id == source_id;
                });
            if (existing == result.source_quality.end()) {
                result.source_quality.push_back(ap::SensorSourceQuality{
                    source_id,
                    ap::clampSensorQuality(quality_factor),
                    valid});
            } else {
                existing->quality_factor = existing->valid
                    ? std::min(existing->quality_factor,
                               ap::clampSensorQuality(quality_factor))
                    : ap::clampSensorQuality(quality_factor);
                existing->valid = existing->valid || valid;
            }
        };

        if (valid_values.size() == 2 &&
            !ap::SensorVotingAlgorithms::measurementsAgreeWithinTolerance(
                valid_values[0], valid_values[1], tolerance)) {
            result.valid = false;
            result.discrepancy = true;
            result.unresolved_disagreement = true;
            return result;
        }

        if (config_.enable_redundancy_voting && sensor_voting_algorithms_) {
            ap::RedundancyLevel redundancy_level = ap::RedundancyLevel::SIMPLEX;
            if (measurements.size() >= 4) {
                redundancy_level = ap::RedundancyLevel::QUADRUPLEX;
            } else if (measurements.size() == 3) {
                redundancy_level = ap::RedundancyLevel::TRIPLEX;
            } else if (measurements.size() == 2) {
                redundancy_level = ap::RedundancyLevel::DUPLEX;
            }

            const ap::SensorVotingAlgorithms::VotingResult voting_result =
                sensor_voting_algorithms_->adaptiveVoting(
                    measurements, redundancy_level, tolerance);
            if (voting_result.valid_sensors.empty() ||
                !std::isfinite(voting_result.voted_value)) {
                result.valid = false;
                result.discrepancy = true;
                return result;
            }

            result.value = voting_result.voted_value;
            result.confidence = ap::clampSensorQuality(voting_result.confidence);
            result.uncertainty = std::max(
                result.uncertainty,
                std::isfinite(voting_result.uncertainty)
                    ? std::max(0.0, voting_result.uncertainty)
                    : 0.0);
            result.degraded = voting_result.degraded_mode;
            result.discrepancy = !voting_result.rejected_sensors.empty();
            for (const auto& sensor_id : voting_result.valid_sensors) {
                record_source(sensor_id, true);
            }
            for (const auto& sensor_id : voting_result.rejected_sensors) {
                record_source(sensor_id, false);
                ap::appendUniqueSensorSource(
                    result.rejected_sources,
                    ap::sourceIdFromMeasurementId(sensor_id));
            }
        } else {
            std::sort(valid_values.begin(), valid_values.end());
            const size_t middle = valid_values.size() / 2;
            result.value = valid_values[middle];
            if (valid_values.size() % 2 == 0) {
                result.value = (valid_values[middle - 1] + valid_values[middle]) * 0.5;
            }
            result.confidence = valid_values.size() > 1 ? 1.0 : 0.75;
            for (const auto& measurement : measurements) {
                if (measurement.is_valid &&
                    measurement.health != ap::SensorHealth::FAILED &&
                    std::isfinite(measurement.value)) {
                    record_source(measurement.sensor_id, true);
                }
            }
        }

        if (valid_values.size() > 1) {
            const auto bounds = std::minmax_element(
                valid_values.begin(), valid_values.end());
            result.discrepancy = result.discrepancy ||
                                 (*bounds.second - *bounds.first > tolerance);
        }
        return result;
    };

    const auto fuse_scalar = [&](const auto& has_source,
                                 const auto& is_valid,
                                 const auto& get_value,
                                 const auto& get_timestamp,
                                 const char* field_name,
                                 double tolerance) {
        std::vector<ap::SensorMeasurement> measurements;
        measurements.reserve(active_sources.size());
        for (const SensorDataMapping* source : active_sources) {
            if (!has_source(*source)) {
                continue;
            }
            const double value = get_value(*source);
            measurements.push_back(make_measurement(
                source, field_name, value, is_valid(*source),
                get_timestamp(*source)));
        }
        return finalize_fusion(measurements, tolerance);
    };

    const auto fuse_heading = [&](const auto& has_source,
                                  const auto& is_valid,
                                  const auto& get_value,
                                  const auto& get_timestamp,
                                  double tolerance) {
        std::vector<ap::SensorMeasurement> measurements;
        measurements.reserve(active_sources.size());
        for (const SensorDataMapping* source : active_sources) {
            if (!has_source(*source)) {
                continue;
            }
            const double value = get_value(*source);
            if (!std::isfinite(value)) {
                continue;
            }
            double normalized = std::fmod(value, 360.0);
            if (normalized < 0.0) {
                normalized += 360.0;
            }
            measurements.push_back(make_measurement(
                source, "heading", normalized, is_valid(*source),
                get_timestamp(*source)));
        }
        if (measurements.empty()) {
            return FusionValue{};
        }

        const double reference = measurements.front().value;
        for (auto& measurement : measurements) {
            while (measurement.value - reference > 180.0) {
                measurement.value -= 360.0;
            }
            while (measurement.value - reference < -180.0) {
                measurement.value += 360.0;
            }
        }

        FusionValue result = finalize_fusion(measurements, tolerance);
        if (result.valid) {
            result.value = std::fmod(result.value, 360.0);
            if (result.value < 0.0) {
                result.value += 360.0;
            }
        }
        return result;
    };

    bool discrepancy_detected = false;
    bool reduced_redundancy = false;
    const auto apply_quality = [&](const FusionValue& result) {
        discrepancy_detected = discrepancy_detected || result.discrepancy;
        reduced_redundancy = reduced_redundancy ||
                             (result.valid && result.count < 2);
        if (!result.valid) {
            fused.sensor_data.fusion_metadata.unresolved_disagreement =
                fused.sensor_data.fusion_metadata.unresolved_disagreement ||
                result.unresolved_disagreement;
            fused.sensor_data.fusion_metadata.degraded =
                fused.sensor_data.fusion_metadata.degraded ||
                result.unresolved_disagreement;
            return;
        }

        auto& oldest = fused.sensor_data.state.oldest_contributing_sample;
        if (oldest == ap::TimePoint{} || result.first_acquisition < oldest) {
            oldest = result.first_acquisition;
        }
        auto& metadata = fused.sensor_data.fusion_metadata;
        const bool metadata_was_valid = metadata.valid;
        if (!metadata_was_valid) {
            metadata.quality_factor = ap::clampSensorQuality(
                result.quality_factor);
            metadata.confidence = ap::clampSensorQuality(result.confidence);
            metadata.uncertainty = result.uncertainty;
        } else {
            metadata.quality_factor = std::min(
                ap::clampSensorQuality(metadata.quality_factor),
                ap::clampSensorQuality(result.quality_factor));
            metadata.confidence = std::min(
                ap::clampSensorQuality(metadata.confidence),
                ap::clampSensorQuality(result.confidence));
            metadata.uncertainty = std::max(metadata.uncertainty,
                                            result.uncertainty);
        }
        metadata.valid = true;
        metadata.degraded = metadata.degraded || result.degraded;
        if (metadata.source_id.empty()) {
            metadata.source_id = result.source_id;
        }
        for (const auto& source_id : result.contributing_sources) {
            ap::appendUniqueSensorSource(metadata.contributing_sources,
                                          source_id);
        }
        for (const auto& source_id : result.rejected_sources) {
            ap::addRejectedSensorSource(metadata, source_id);
        }
        for (const auto& source_quality : result.source_quality) {
            ap::addSensorSourceQuality(metadata,
                                       source_quality.source_id,
                                       source_quality.quality_factor,
                                       source_quality.valid);
        }
    };

    if (fused.sensor_data.state.aircraft_configuration_required) {
        FusionValue configuration;
        const ap::AircraftState* reference = nullptr;
        for (const auto* source : active_sources) {
            const auto& state = source->sensor_data.state;
            if (!source->configuration_from_arinc || !state.aircraft_configuration_valid ||
                !is_fresh_sample(source->configuration_timestamp)) continue;

            const auto& id = source_names.at(source);
            const double quality = sensor_quality(source->sensor_data);
            if (!reference) {
                reference = &state;
                configuration.source_id = id;
                configuration.first_acquisition = source->configuration_timestamp;
                configuration.quality_factor = quality;
            } else if (!Configuration::sameConfiguration(*reference, state)) {
                configuration.discrepancy = true;
                configuration.unresolved_disagreement = true;
                break;
            }
            ++configuration.count;
            configuration.first_acquisition = std::min(
                configuration.first_acquisition, source->configuration_timestamp);
            configuration.quality_factor = std::min(configuration.quality_factor, quality);
            configuration.contributing_sources.push_back(id);
            configuration.source_quality.push_back({id, quality, true});
        }
        configuration.valid = reference && !configuration.discrepancy;
        configuration.degraded = configuration.count < 2;
        configuration.confidence = configuration.degraded ? 0.75 : 1.0;
        apply_quality(configuration);
        if (configuration.valid) {
            Configuration::copyConfiguration(*reference, fused.sensor_data.state);
            fused.configuration_from_arinc = true;
            fused.configuration_timestamp = configuration.first_acquisition;
            fused.sensor_data.state.aircraft_configuration_timestamp = fused.configuration_timestamp;
        }
    }

    const FusionValue airspeed = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.airspeed_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.airspeed_from_arinc && source.sensor_data.airspeed_valid;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.airspeed;
        },
        [](const SensorDataMapping& source) {
            return source.airspeed_timestamp;
        },
        "airspeed",
        ap::SensorDisagreementLimits::airspeed_knots);
    apply_quality(airspeed);
    if (airspeed.valid) {
        fused.sensor_data.state.airspeed = airspeed.value;
        fused.sensor_data.airspeed_knots = airspeed.value;
        fused.sensor_data.airspeed_valid = true;
        fused.airspeed_from_arinc = true;
        fused.airspeed_timestamp = airspeed.latest_acquisition;
    }

    const FusionValue altitude = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.altitude_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.altitude_from_arinc && source.sensor_data.altitude_valid;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.altitude;
        },
        [](const SensorDataMapping& source) {
            return source.altitude_timestamp;
        },
        "altitude",
        ap::SensorDisagreementLimits::altitude_feet);
    apply_quality(altitude);
    if (altitude.valid) {
        fused.sensor_data.state.altitude = altitude.value;
        fused.sensor_data.altitude_ft = altitude.value;
        fused.sensor_data.altitude_valid = true;
        fused.altitude_from_arinc = true;
    }

    const FusionValue pitch = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.pitch_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.pitch_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.attitude.pitch;
        },
        [](const SensorDataMapping& source) {
            return source.pitch_timestamp;
        },
        "pitch",
        ap::SensorDisagreementLimits::attitude_degrees);
    apply_quality(pitch);
    if (pitch.valid) {
        fused.sensor_data.state.attitude.pitch = pitch.value;
        fused.sensor_data.attitude.pitch = pitch.value;
        fused.pitch_from_arinc = true;
    }

    const FusionValue roll = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.roll_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.roll_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.attitude.roll;
        },
        [](const SensorDataMapping& source) {
            return source.roll_timestamp;
        },
        "roll",
        ap::SensorDisagreementLimits::attitude_degrees);
    apply_quality(roll);
    if (roll.valid) {
        fused.sensor_data.state.attitude.roll = roll.value;
        fused.sensor_data.attitude.roll = roll.value;
        fused.roll_from_arinc = true;
    }

    const FusionValue heading = fuse_heading(
        [](const SensorDataMapping& source) {
            return source.heading_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.heading_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.attitude.yaw;
        },
        [](const SensorDataMapping& source) {
            return source.heading_timestamp;
        },
        ap::SensorDisagreementLimits::heading_degrees);
    apply_quality(heading);
    if (heading.valid) {
        fused.sensor_data.state.attitude.yaw = heading.value;
        fused.sensor_data.state.heading = heading.value;
        fused.sensor_data.attitude.yaw = heading.value;
        fused.heading_from_arinc = true;
    }

    fused.attitude_from_arinc = fused.pitch_from_arinc && fused.roll_from_arinc &&
                                fused.heading_from_arinc;
    fused.sensor_data.attitude_valid = fused.attitude_from_arinc;

    const auto usable_aoa = [&](const SensorDataMapping& source) {
        const double value = source.sensor_data.state.angle_of_attack;
        return source.aoa_from_arinc && source.sensor_data.aoa_valid &&
               value >= -20.0 && value <= 30.0 &&
               sensor_quality(source.sensor_data) > 0.0;
    };
    const FusionValue aoa = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.aoa_from_arinc;
        },
        usable_aoa,
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.angle_of_attack;
        },
        [](const SensorDataMapping& source) {
            return source.aoa_timestamp;
        },
        "angle_of_attack",
        ap::SensorDisagreementLimits::aoa_degrees);
    apply_quality(aoa);
    if (aoa.valid) {
        fused.sensor_data.state.angle_of_attack = aoa.value;
        fused.sensor_data.aoa_deg = aoa.value;
        fused.sensor_data.aoa_valid = true;
        fused.aoa_from_arinc = true;
    }
    fused.aoa_rejected_sources = aoa.rejected_sources;

    std::shared_ptr<ap::SensorInterface> sensor_interface;
    {
        std::lock_guard<std::mutex> lock(sensor_interface_mutex_);
        sensor_interface = sensor_interface_.lock();
    }
    size_t channel_index = 0;
    const auto populate_probe = [&](const std::string& source_name, const std::string& probe_id) {
        if (channel_index >= aoa_channels.size()) return;
        const auto& channel = aoa_channels[channel_index++];
        channel.sensor_id = probe_id;
        if (!source_ids.empty() &&
            std::find(source_ids.begin(), source_ids.end(), source_name) ==
                source_ids.end()) {
            return;
        }

        const auto source = source_sensor_data_.find(source_name);
        if (source == source_sensor_data_.end()) {
            return;
        }

        const SensorDataMapping& mapping = source->second;
        const double value = mapping.sensor_data.state.angle_of_attack;
        const bool has_reading = mapping.aoa_from_arinc &&
            mapping.sensor_data.aoa_valid && std::isfinite(value);
        const bool reading_available = has_reading &&
            is_fresh_sample(mapping.aoa_timestamp);
        const double quality = reading_available
            ? sensor_quality(mapping.sensor_data)
            : 0.0;
        const bool rejected = std::find(
            aoa.rejected_sources.begin(), aoa.rejected_sources.end(), source_name) !=
            aoa.rejected_sources.end();
        channel.reading_available = reading_available;
        channel.valid = reading_available && usable_aoa(mapping) && !rejected;
        channel.value = has_reading ? value : 0.0;
        channel.quality = quality;
        channel.timestamp = mapping.aoa_timestamp;
    };
    if (sensor_interface) {
        for (const auto& registration : sensor_interface->getRegisteredSensorSources()) {
            if (registration.kind == ap::SensorInterface::SensorSourceKind::BUS &&
                registration.type == ap::SensorInterface::SensorSourceType::ANGLE_OF_ATTACK &&
                registration.critical) {
                populate_probe(registration.interface_name, registration.physical_sensor_id);
            }
        }
    }
    if (channel_index == 0) {
        // Preserve slots for quiet buses without assuming they use distinct probes.
        std::vector<std::string> names;
        names.reserve(source_sensor_data_.size());
        for (const auto& entry : source_sensor_data_) names.push_back(entry.first);
        std::sort(names.begin(), names.end());
        for (const auto& name : names) populate_probe(name, {});
    }
    aoa_status.aoa_degraded = aoa_status.countValidPhysicalAoASensors() < 2;
    aoa_status.updateAggregateStatus();

    const FusionValue vertical_speed = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.vertical_speed_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.vertical_speed_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.vertical_speed;
        },
        [](const SensorDataMapping& source) {
            return source.vertical_speed_timestamp;
        },
        "vertical_speed",
        100.0);
    apply_quality(vertical_speed);
    if (vertical_speed.valid) {
        fused.sensor_data.state.vertical_speed = vertical_speed.value;
        fused.vertical_speed_from_arinc = true;
    }

    const FusionValue pitch_rate = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.rates_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.rates_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.pitch_rate;
        },
        [](const SensorDataMapping& source) {
            return source.pitch_rate_timestamp;
        },
        "pitch_rate",
        ap::SensorDisagreementLimits::angular_rate_degrees_per_second);
    const FusionValue roll_rate = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.rates_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.rates_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.roll_rate;
        },
        [](const SensorDataMapping& source) {
            return source.roll_rate_timestamp;
        },
        "roll_rate",
        ap::SensorDisagreementLimits::angular_rate_degrees_per_second);
    const FusionValue yaw_rate = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.rates_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.rates_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.yaw_rate;
        },
        [](const SensorDataMapping& source) {
            return source.yaw_rate_timestamp;
        },
        "yaw_rate",
        ap::SensorDisagreementLimits::angular_rate_degrees_per_second);
    apply_quality(pitch_rate);
    apply_quality(roll_rate);
    apply_quality(yaw_rate);
    if (pitch_rate.valid && roll_rate.valid && yaw_rate.valid) {
        fused.sensor_data.state.pitch_rate = pitch_rate.value;
        fused.sensor_data.state.roll_rate = roll_rate.value;
        fused.sensor_data.state.yaw_rate = yaw_rate.value;
        fused.sensor_data.rates_valid = true;
        fused.rates_from_arinc = true;
    }

    const FusionValue normal_acceleration = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.normal_acceleration_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.normal_acceleration_from_arinc &&
                   source.sensor_data.state.normal_acceleration_valid;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.nz;
        },
        [](const SensorDataMapping& source) {
            return source.normal_acceleration_timestamp;
        },
        "normal_acceleration",
        ap::SensorDisagreementLimits::normal_load_g);
    apply_quality(normal_acceleration);
    if (normal_acceleration.valid) {
        fused.sensor_data.state.nz = normal_acceleration.value;
        fused.sensor_data.state.load_factor_g = normal_acceleration.value;
        fused.sensor_data.state.normal_acceleration_valid = true;
        fused.normal_acceleration_from_arinc = true;
        fused.normal_acceleration_timestamp =
            normal_acceleration.latest_acquisition;
    }

    const FusionValue ground_speed = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.ground_speed_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.ground_speed_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.ground_speed;
        },
        [](const SensorDataMapping& source) {
            return source.ground_speed_timestamp;
        },
        "ground_speed",
        5.0);
    apply_quality(ground_speed);
    if (ground_speed.valid) {
        fused.sensor_data.state.ground_speed = ground_speed.value;
        fused.ground_speed_from_arinc = true;
    }

    const auto full_velocity = [&](const SensorDataMapping& source) {
        return hasHorizontalVelocity(source, now, effective_timeout) &&
               hasDownVelocity(source, now, effective_timeout);
    };
    const bool any_full_velocity = std::any_of(active_sources.begin(), active_sources.end(),
        [&](const auto* source) { return full_velocity(*source); });
    const auto horizontal_velocity = [&](const SensorDataMapping& source) {
        return any_full_velocity ? full_velocity(source)
                                 : hasHorizontalVelocity(source, now, effective_timeout);
    };
    const FusionValue north_velocity = fuse_scalar(
        [](const SensorDataMapping& source) { return source.north_velocity_from_arinc; },
        horizontal_velocity,
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.velocity_x;
        },
        [](const SensorDataMapping& source) {
            return source.north_velocity_timestamp;
        },
        "north_velocity",
        1.0);
    const FusionValue east_velocity = fuse_scalar(
        [](const SensorDataMapping& source) { return source.east_velocity_from_arinc; },
        horizontal_velocity,
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.velocity_y;
        },
        [](const SensorDataMapping& source) {
            return source.east_velocity_timestamp;
        },
        "east_velocity",
        1.0);
    const FusionValue down_velocity = fuse_scalar(
        [](const SensorDataMapping& source) { return source.down_velocity_from_arinc; },
        full_velocity,
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.velocity_z;
        },
        [](const SensorDataMapping& source) {
            return source.down_velocity_timestamp;
        },
        "down_velocity",
        1.0);
    apply_quality(north_velocity);
    apply_quality(east_velocity);
    apply_quality(down_velocity);
    if (north_velocity.valid && east_velocity.valid) {
        auto& state = fused.sensor_data.state;
        state.velocity_x = north_velocity.value;
        state.velocity_y = east_velocity.value;
        state.track_valid = ap::sensor_coordinates::groundTrackDegrees(
            state.velocity_x, state.velocity_y, state.track);
        fused.north_velocity_from_arinc = fused.east_velocity_from_arinc = true;
        if (down_velocity.valid) {
            state.velocity_z = down_velocity.value;
            fused.sensor_data.inertial_velocity_valid = fused.down_velocity_from_arinc = true;
        }
    }

    const auto has_fresh_high_precision_position = [&](const SensorDataMapping& source) {
        return source.high_precision_gps_position_valid &&
            source.latitude_from_arinc && source.longitude_from_arinc &&
            is_fresh_sample(source.latitude_timestamp) &&
            is_fresh_sample(source.longitude_timestamp);
    };
    const bool high_precision_position_available = std::any_of(
        active_sources.begin(), active_sources.end(),
        [&](const SensorDataMapping* source) {
            return has_fresh_high_precision_position(*source);
        });
    const auto gps_position_source_available = [&](const SensorDataMapping& source) {
        return source.latitude_from_arinc && source.longitude_from_arinc &&
            (!high_precision_position_available ||
             has_fresh_high_precision_position(source));
    };
    const FusionValue latitude = fuse_scalar(
        gps_position_source_available,
        gps_position_source_available,
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.position.latitude;
        },
        [](const SensorDataMapping& source) {
            return source.latitude_timestamp;
        },
        "latitude",
        0.001);
    const FusionValue longitude = fuse_scalar(
        gps_position_source_available,
        gps_position_source_available,
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.position.longitude;
        },
        [](const SensorDataMapping& source) {
            return source.longitude_timestamp;
        },
        "longitude",
        0.001);
    apply_quality(latitude);
    apply_quality(longitude);
    if (latitude.valid && longitude.valid) {
        fused.sensor_data.state.position.latitude = latitude.value;
        fused.sensor_data.state.position.longitude = longitude.value;
        fused.sensor_data.gps_latitude_deg = latitude.value;
        fused.sensor_data.gps_longitude_deg = longitude.value;
        fused.sensor_data.gps_valid = true;
        fused.high_precision_gps_position_valid =
            high_precision_position_available;
        fused.latitude_from_arinc = fused.longitude_from_arinc = true;
        fused.latitude_timestamp = latitude.latest_acquisition;
        fused.longitude_timestamp = longitude.latest_acquisition;
        updateEcefPosition(fused.sensor_data);

        bool accuracy_valid = high_precision_position_available;
        double horizontal_accuracy_m = 0.0;
        auto oldest_accuracy_time = now;
        for (const SensorDataMapping* source : active_sources) {
            if (!has_fresh_high_precision_position(*source)) continue;
            if (!is_fresh_sample(source->gps_horizontal_accuracy_timestamp) ||
                !source->sensor_data.gps_valid ||
                !source->sensor_data.gps_horizontal_accuracy_valid) {
                accuracy_valid = false;
                break;
            }
            horizontal_accuracy_m = std::max(
                horizontal_accuracy_m, source->sensor_data.gps_horizontal_accuracy_meters);
            oldest_accuracy_time = std::min(
                oldest_accuracy_time, source->gps_horizontal_accuracy_timestamp);
        }
        if (accuracy_valid) {
            fused.sensor_data.gps_horizontal_accuracy_valid = true;
            fused.sensor_data.gps_horizontal_accuracy_meters = horizontal_accuracy_m;
            fused.gps_horizontal_accuracy_timestamp = oldest_accuracy_time;
            auto& oldest = fused.sensor_data.state.oldest_contributing_sample;
            oldest = std::min(oldest, oldest_accuracy_time);
        }
    }

    const FusionValue mach = fuse_scalar(
        [](const SensorDataMapping& source) {
            return source.mach_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.mach_from_arinc;
        },
        [](const SensorDataMapping& source) {
            return source.sensor_data.state.mach_number;
        },
        [](const SensorDataMapping& source) {
            return source.mach_timestamp;
        },
        "mach",
        0.02);
    apply_quality(mach);
    if (mach.valid) {
        fused.sensor_data.state.mach_number = mach.value;
        fused.mach_from_arinc = true;
    }

    auto latest_timestamp = zero_time;
    for (const SensorDataMapping* source : active_sources) {
        latest_timestamp = std::max(latest_timestamp, source->mapping_timestamp);
    }
    fused.mapping_timestamp = latest_timestamp;
    fused.sensor_data.timestamp = latest_timestamp;
    fused.sensor_data.state.timestamp = latest_timestamp;
    const double base_quality = discrepancy_detected ? 0.5 :
                                (reduced_redundancy ? 0.75 : 1.0);
    fused.sensor_data.signalQuality = base_quality;
    if (fused.sensor_data.fusion_metadata.valid) {
        fused.sensor_data.fusion_metadata.quality_factor = std::min(
            ap::clampSensorQuality(fused.sensor_data.fusion_metadata.quality_factor),
            base_quality);
        fused.sensor_data.fusion_metadata.confidence = ap::clampSensorQuality(
            fused.sensor_data.fusion_metadata.confidence);
        fused.sensor_data.fusion_metadata.fusion_time = latest_timestamp;
        fused.sensor_data.fusion_metadata.degraded =
            fused.sensor_data.fusion_metadata.degraded || base_quality < 1.0;
        fused.sensor_data.signalQuality =
            fused.sensor_data.fusion_metadata.quality_factor;
    }
    fused.sensor_data.state.sensor_degradation = 1.0 - fused.sensor_data.signalQuality;
    fused.sensor_data.origin = ap::SensorDataOrigin::FUSED_STATE_ESTIMATE;
    fused.sensor_data.state.origin = ap::SensorDataOrigin::FUSED_STATE_ESTIMATE;
    fused.sensor_data.fusion_metadata.origin =
        ap::SensorDataOrigin::FUSED_STATE_ESTIMATE;
    return fused;
}

ARINC429SensorInputAdapter::SourceActivity
ARINC429SensorInputAdapter::assessSourcesLocked(const SensorDataMapping& fused) const {
    using Sensor = ap::SensorInterface;
    using Type = Sensor::SensorSourceType;
    const auto now = std::chrono::steady_clock::now();
    const auto fresh = [&](ap::TimePoint time) {
        return time != ap::TimePoint{} && time <= now && now - time <= config_.stale_data_timeout;
    };
    SourceActivity result;
    size_t control_sources = 0;
    size_t position_sources = 0;
    for (const auto& [name, source] : source_sensor_data_) {
        const auto& data = source.sensor_data;
        const auto& state = data.state;
        const bool rejected = std::find(fused.aoa_rejected_sources.begin(),
            fused.aoa_rejected_sources.end(), name) != fused.aoa_rejected_sources.end();
        const bool control = !rejected && hasControlMeasurements(source, now);
        const bool position = source.latitude_from_arinc && source.longitude_from_arinc &&
            fresh(source.latitude_timestamp) && fresh(source.longitude_timestamp) &&
            Sensor::sourceSampleCoversType(data, Type::POSITION);
        if (control) ++control_sources;
        if (position) ++position_sources;

        // An individual field can still be useful when its control channel is incomplete.
        const bool airspeed = source.airspeed_from_arinc && data.airspeed_valid &&
            fresh(source.airspeed_timestamp) && state.airspeed >= 40.0 && state.airspeed <= 500.0;
        const bool altitude = source.altitude_from_arinc && data.altitude_valid &&
            fresh(source.altitude_timestamp) && state.altitude >= 0.0 && state.altitude <= 50000.0;
        const bool aoa = !rejected && source.aoa_from_arinc && fresh(source.aoa_timestamp) &&
            ap::clampSensorQuality(data.signalQuality) > 0.0 &&
            Sensor::sourceSampleCoversType(data, Type::ANGLE_OF_ATTACK);
        const bool inertial = source.attitude_from_arinc && source.heading_from_arinc &&
            source.rates_from_arinc && fresh(source.pitch_timestamp) &&
            fresh(source.roll_timestamp) && fresh(source.heading_timestamp) &&
            fresh(source.pitch_rate_timestamp) && fresh(source.roll_rate_timestamp) &&
            fresh(source.yaw_rate_timestamp) && Sensor::sourceSampleCoversType(data, Type::INERTIAL);
        if (airspeed || altitude || aoa || inertial || position ||
            hasHorizontalVelocity(source, now, config_.stale_data_timeout) ||
            hasDownVelocity(source, now, config_.stale_data_timeout)) {
            ++result.active_count;
        }
    }

    const auto& data = fused.sensor_data;
    result.data_valid = control_sources > 0 && fused.heading_from_arinc &&
        (!data.state.aircraft_configuration_required || data.state.aircraft_configuration_valid) &&
        Sensor::sourceSampleCoversType(data, Type::AIR_DATA) &&
        Sensor::sourceSampleCoversType(data, Type::INERTIAL) &&
        Sensor::sourceSampleCoversType(data, Type::ANGLE_OF_ATTACK);
    result.redundant = result.data_valid && control_sources >= 2 && position_sources >= 2 &&
        data.state.sensor_status.countValidPhysicalAoASensors() >= 2;
    return result;
}

void ARINC429SensorInputAdapter::deliverSensorDataToFCC(bool scheduled) {
    std::shared_ptr<ap::FlightControlComputer> fcc;
    FCCConnection connection;
    {
        std::lock_guard<std::mutex> lock(fcc_mutex_);
        fcc = fcc_.lock();
        connection = fcc_connection_;
        if (scheduled != (connection == FCCConnection::SCHEDULED_FUSION)) return;
    }

    std::shared_ptr<ap::SensorInterface> sensor_interface;
    bool sensor_interface_required = false;
    uint64_t revision;
    {
        std::lock_guard<std::mutex> lock(sensor_interface_mutex_);
        sensor_interface = sensor_interface_.lock();
        sensor_interface_required = sensor_interface_required_;
        revision = connection_revision_;
    }

    if (!fcc && !sensor_interface && !sensor_interface_required) {
        return;
    }

    SensorDataMapping fused_mapping;
    std::vector<ap::SensorInterface::RedundantSourceSample> source_samples;
    std::vector<std::optional<ap::SensorData>> validated_source_samples;
    std::vector<std::string> expected_fep_source_names;
    std::vector<std::string> fcc_source_names;
    const auto sort_source_names = [this](std::vector<std::string>& names, std::size_t reserved) {
        const auto priority = [this](const std::string& source_name) {
            const auto found = std::find(
                config_.authoritative_source_priority.begin(),
                config_.authoritative_source_priority.end(), source_name);
            return found == config_.authoritative_source_priority.end()
                ? config_.authoritative_source_priority.size()
                : static_cast<size_t>(std::distance(
                      config_.authoritative_source_priority.begin(), found));
        };
        std::stable_sort(names.begin() + reserved, names.end(),
                         [&priority](const std::string& first,
                                     const std::string& second) {
            const size_t first_priority = priority(first);
            const size_t second_priority = priority(second);
            return first_priority == second_priority
                ? first < second
                : first_priority < second_priority;
        });
    };
    SensorRegistrations registrations;
    if (sensor_interface) {
        registrations = sensor_interface->getRegisteredSensorSources();
        for (const auto& registration : registrations) {
            if (registration.kind ==
                    ap::SensorInterface::SensorSourceKind::BUS &&
                registration.type ==
                    ap::SensorInterface::SensorSourceType::AIR_DATA &&
                std::find(expected_fep_source_names.begin(),
                          expected_fep_source_names.end(),
                          registration.interface_name) ==
                    expected_fep_source_names.end()) {
                expected_fep_source_names.push_back(registration.interface_name);
            }
        }
        if (!config_.authoritative_source_priority.empty()) {
            sort_source_names(expected_fep_source_names, 0);
        }
    }

    if (fcc) {
        const auto configured_sources = fcc->getConfiguredSensorSourceIds();
        if (configured_sources) {
            fcc_source_names.assign(configured_sources->begin(),
                                    configured_sources->end());
        }
    }

    std::vector<ap::AircraftState> fep_channel_states;
    bool fep_source_activity = false;
    {
        std::lock_guard<std::mutex> lock(sensor_data_mutex_);
        if (awaiting_first_frame_ && connection != FCCConnection::DIRECT_INPUT) {
            const auto activity = assessSourcesLocked(fuseSensorMappingsLocked());
            if (activity.active_count != 0) awaiting_first_frame_ = false;
            if (!activity.redundant) return;
        }

        if (fcc_source_names.empty()) {
            // Registration and configured priority survive an interface disconnect.
            const auto& preferred = config_.authoritative_source_priority.empty()
                ? expected_fep_source_names : config_.authoritative_source_priority;
            const auto reserved = std::min<std::size_t>(2, preferred.size());
            fcc_source_names.reserve(reserved + source_sensor_data_.size());
            fcc_source_names.insert(fcc_source_names.end(), preferred.begin(),
                                    preferred.begin() + reserved);
            for (const auto& entry : source_sensor_data_) {
                if (std::find(fcc_source_names.begin(), fcc_source_names.end(), entry.first) ==
                    fcc_source_names.end()) {
                    fcc_source_names.push_back(entry.first);
                }
            }
            sort_source_names(fcc_source_names, reserved);
        }

        const auto now = std::chrono::steady_clock::now();
        // Keep one 50 Hz release period in reserve for downstream validation.
        const auto scheduled_control_input_age =
            ap::AircraftStatePublisher::maximum_control_state_age - MAX_UPDATE_PERIOD;
        validated_source_samples.reserve(fcc_source_names.size());
        source_samples.reserve(fcc_source_names.size());
        for (const auto& source_id : fcc_source_names) {
            const auto source = source_sensor_data_.find(source_id);
            std::optional<ap::SensorData> validated_sample;
            if (source != source_sensor_data_.end()) {
                validated_sample = getValidatedSensorDataForSourceLocked(
                    source_id, busAoAProbeId(registrations, source_id), source->second, now);
            }
            if (connection == FCCConnection::SCHEDULED_FUSION && validated_sample &&
                !ap::isSensorSampleFresh(
                    ap::AircraftStatePublisher::oldestContributingSample(*validated_sample),
                    now, scheduled_control_input_age)) {
                validated_sample.reset();
            }
            validated_source_samples.push_back(validated_sample);

            ap::SensorInterface::RedundantSourceSample sample;
            sample.interface_name = source_id;
            sample.freshness_timeout = config_.stale_data_timeout;
            if (source != source_sensor_data_.end()) {
                sample.sensor_data = source->second.sensor_data;
                sample.air_data_timestamp = std::min(
                    source->second.airspeed_timestamp,
                    source->second.altitude_timestamp);
                sample.airspeed_timestamp = source->second.airspeed_timestamp;
                sample.aoa_timestamp = source->second.aoa_from_arinc
                    ? source->second.aoa_timestamp
                    : ap::TimePoint{};
                sample.inertial_timestamp = std::min({
                    source->second.pitch_timestamp,
                    source->second.roll_timestamp,
                    source->second.heading_timestamp,
                    source->second.pitch_rate_timestamp,
                    source->second.roll_rate_timestamp,
                    source->second.yaw_rate_timestamp});
                sample.position_timestamp = std::min(
                    source->second.latitude_timestamp,
                    source->second.longitude_timestamp);
                source_samples.push_back(std::move(sample));
            }
        }
        const auto aggregate_freshness_timeout =
            connection == FCCConnection::SCHEDULED_FUSION
                ? scheduled_control_input_age
                : std::chrono::milliseconds::max();
        fused_mapping = fuseSensorMappingsLocked(
            fcc_source_names, aggregate_freshness_timeout);
        for (auto& sample : source_samples) {
            sample.aoa_rejected = std::find(
                fused_mapping.aoa_rejected_sources.begin(),
                fused_mapping.aoa_rejected_sources.end(), sample.interface_name) !=
                fused_mapping.aoa_rejected_sources.end();
        }

        if (expected_fep_source_names.empty()) {
            expected_fep_source_names = fcc_source_names;
        }

        const auto zero_time = std::chrono::steady_clock::time_point{};
        const auto is_fresh = [now, this](
                                  std::chrono::steady_clock::time_point timestamp) {
            return ap::isSensorSampleFresh(timestamp, now, config_.stale_data_timeout);
        };
        const double invalid_value = std::numeric_limits<double>::quiet_NaN();
        const auto invalid_state = [invalid_value]() {
            ap::AircraftState state;
            state.airspeed = invalid_value;
            state.angle_of_attack = invalid_value;
            state.attitude.roll = invalid_value;
            state.attitude.pitch = invalid_value;
            state.nz = invalid_value;
            state.load_factor_g = invalid_value;
            state.normal_acceleration_valid = false;
            return state;
        };

        fep_channel_states.reserve(2);
        for (size_t channel = 0; channel < 2; ++channel) {
            ap::AircraftState channel_state = invalid_state();
            if (channel < expected_fep_source_names.size()) {
                const auto source = source_sensor_data_.find(
                    expected_fep_source_names[channel]);
                if (source != source_sensor_data_.end()) {
                    const SensorDataMapping& mapping = source->second;
                    fep_source_activity = fep_source_activity ||
                        mapping.mapping_timestamp != zero_time;
                    channel_state = mapping.sensor_data.state;

                    if (!mapping.airspeed_from_arinc ||
                        !mapping.sensor_data.airspeed_valid ||
                        !is_fresh(mapping.airspeed_timestamp)) {
                        channel_state.airspeed = invalid_value;
                    }
                    if (!mapping.aoa_from_arinc ||
                        !mapping.sensor_data.aoa_valid ||
                        !is_fresh(mapping.aoa_timestamp)) {
                        channel_state.angle_of_attack = invalid_value;
                    }
                    if (!mapping.roll_from_arinc ||
                        !is_fresh(mapping.roll_timestamp)) {
                        channel_state.attitude.roll = invalid_value;
                    }
                    if (!mapping.pitch_from_arinc ||
                        !is_fresh(mapping.pitch_timestamp)) {
                        channel_state.attitude.pitch = invalid_value;
                    }
                    const bool normal_acceleration_fresh =
                        mapping.normal_acceleration_from_arinc &&
                        mapping.sensor_data.state.normal_acceleration_valid &&
                        is_fresh(mapping.normal_acceleration_timestamp) &&
                        std::isfinite(mapping.sensor_data.state.nz);
                    channel_state.normal_acceleration_valid =
                        normal_acceleration_fresh;
                    if (normal_acceleration_fresh) {
                        channel_state.load_factor_g = channel_state.nz;
                    } else {
                        channel_state.nz = invalid_value;
                        channel_state.load_factor_g = invalid_value;
                    }
                }
            }
            fep_channel_states.push_back(channel_state);
        }
    }
    ap::SensorData sensor_data = fused_mapping.sensor_data;
    ap::SensorInterface::InputValidationResult decision;
    bool accepted = !sensor_interface_required;
    bool control_accepted = accepted;
    if (sensor_interface) {
        const auto status = sensor_interface->getRegisteredBusSensorSourceCount() > 0
            ? sensor_interface->updateFromRedundantSources(
                  source_samples, sensor_data, fused_mapping.airspeed_timestamp, &decision)
            : sensor_interface->update(sensor_data, &decision);
        accepted = status == ap::StatusCode::OK;
        control_accepted = accepted && decision.current_control_inputs_accepted;
        if (accepted) sensor_data = std::move(decision.data);
        const auto& rejected = decision.rejected_control_interfaces;
        for (size_t i = 0; i < fcc_source_names.size(); ++i) {
            if (std::find(rejected.begin(), rejected.end(), fcc_source_names[i]) != rejected.end()) {
                validated_source_samples[i].reset();
            }
        }
    }

    if (connection == FCCConnection::DIRECT_INPUT &&
        fused_mapping.sensor_data.state.aircraft_configuration_required) {
        control_accepted = control_accepted &&
            fused_mapping.sensor_data.state.aircraft_configuration_valid;
        for (auto& sample : validated_source_samples) {
            if (sample && !sample->state.aircraft_configuration_valid) sample.reset();
        }
    }

    std::vector<ap::SensorData> selected_samples;
    const bool individually_usable_source_available = std::any_of(
        validated_source_samples.begin(), validated_source_samples.end(),
        [](const auto& sample) { return sample.has_value(); });
    const bool independent_fusion_inputs_available =
        accepted && sensor_data.fusion_metadata.unresolved_disagreement &&
        connection != FCCConnection::DIRECT_INPUT &&
        individually_usable_source_available;
    if (fcc && (control_accepted || independent_fusion_inputs_available) &&
        (!config_.require_redundant_sources || fcc_source_names.size() >= 2)) {
        selected_samples = selectFCCSensorInputs(fcc_source_names, validated_source_samples);
    }
    {
        std::lock_guard<std::mutex> lock(sensor_interface_mutex_);
        if (revision != connection_revision_) return;
        if (connection != FCCConnection::DIRECT_INPUT && !selected_samples.empty()) {
            validated_acquisition_ = std::make_shared<const std::vector<ap::SensorData>>(
                std::move(selected_samples));
        } else {
            validated_acquisition_.reset();
        }
    }

    if (fcc && sensor_interface_required) {
        const ap::SensorData& backup_data = accepted
            ? sensor_data
            : decision.data;
        const bool backup_available = !control_accepted && !independent_fusion_inputs_available &&
            decision.current_airspeed_accepted && fused_mapping.airspeed_from_arinc;
        if (!backup_available ||
            fcc->updateStallProtectionBackupInput(backup_data, fused_mapping.airspeed_timestamp) !=
                ap::StatusCode::OK) {
            fcc->invalidateStallProtectionBackupInput();
        }
    }

    if (!accepted) {
        sensor_data.airspeed_valid = false;
        sensor_data.altitude_valid = false;
        sensor_data.attitude_valid = false;
        sensor_data.aoa_valid = false;
        sensor_data.rates_valid = false;
        sensor_data.gps_valid = false;
        sensor_data.fusion_metadata.valid = false;
        sensor_data.fusion_metadata.contributing_sources.clear();
    }

    bool direct_fep_monitoring_bound = false;
    {
        std::lock_guard<std::mutex> lock(fep_monitoring_mutex_);
        direct_fep_monitoring_bound = !fep_monitoring_.expired();
    }
    if (fcc && fep_source_activity && !direct_fep_monitoring_bound) {
        const ap::StatusCode fep_status =
            fcc->updateFEPRedundantMonitoring(fep_channel_states);
        if (fep_status != ap::StatusCode::OK &&
            fep_status != ap::StatusCode::ERROR_SENSOR_FAILURE) {
            std::cerr << "Redundant FEP monitoring update failed with status "
                      << static_cast<int>(fep_status) << std::endl;
            AP_LOG_ERROR(ap::Subsystem::ENVELOPE_PROTECTION,
                         "Unable to update redundant FEP monitoring channels");
        }
    }

    if (fcc && connection == FCCConnection::DIRECT_INPUT) {
        if (selected_samples.size() == 1) {
            const ap::StatusCode result =
                fcc->updateSensorData(selected_samples.front());
            if (result == ap::StatusCode::OK) {
                recordAcceptedSensorSample(selected_samples.front());
            }
        } else if (selected_samples.size() == 2) {
            ap::SensorData accepted_sample;
            const ap::StatusCode result =
                fcc->updateRedundantSensorData(selected_samples, &accepted_sample);
            if (result == ap::StatusCode::OK) {
                recordAcceptedSensorSample(accepted_sample);
            }
        }
    }

    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        if (sensor_data_callback_) {
            sensor_data_callback_(sensor_data);
        }
    }
}

void ARINC429SensorInputAdapter::calculateUpdateRate() {
    if (!config_.enable_rate_monitoring) {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(history_mutex_);
    const double rate = getCurrentUpdateRateHzLocked(now);
    if (rate > 0.0) {
        const double minimum_rate = minimum_observed_rate_hz_.load();
        if (rate < minimum_rate) {
            minimum_observed_rate_hz_.store(rate);
        }

        const double maximum_rate = maximum_observed_rate_hz_.load();
        if (rate > maximum_rate) {
            maximum_observed_rate_hz_.store(rate);
        }
    }
}

bool ARINC429SensorInputAdapter::isCompleteFreshSensorSample(
    const ap::SensorData& sample,
    ap::TimePoint now) const {
    const auto& metadata = sample.fusion_metadata;
    if (sample.origin != ap::SensorDataOrigin::VALIDATED_SENSOR_SELECTION ||
        sample.state.origin != sample.origin || metadata.origin != sample.origin ||
        !metadata.valid || metadata.source_id.empty() ||
        metadata.contributing_sources.size() != 1 ||
        metadata.contributing_sources.front() != metadata.source_id ||
        metadata.fusion_time != sample.timestamp ||
        !ap::AircraftStatePublisher::isFreshSensorSample(sample, now) ||
        !sample.airspeed_valid || !sample.altitude_valid ||
        !sample.attitude_valid || !sample.aoa_valid || !sample.rates_valid) {
        return false;
    }

    const auto finite = [](double value) { return std::isfinite(value); };
    return finite(sample.state.airspeed) && finite(sample.airspeed_knots) &&
           finite(sample.state.altitude) && finite(sample.altitude_ft) &&
           finite(sample.state.angle_of_attack) && finite(sample.aoa_deg) &&
           finite(sample.state.attitude.pitch) &&
           finite(sample.state.attitude.roll) &&
           finite(sample.state.attitude.yaw) && finite(sample.state.heading) &&
           finite(sample.attitude.pitch) && finite(sample.attitude.roll) &&
           finite(sample.attitude.yaw) && finite(sample.state.pitch_rate) &&
           finite(sample.state.roll_rate) && finite(sample.state.yaw_rate) &&
           finite(sample.state.nx) && finite(sample.state.ny) &&
           finite(sample.state.nz) &&
           (!sample.sideslip_valid || finite(sample.state.sideslip_angle)) &&
           (!sample.gps_valid || (finite(sample.gps_latitude_deg) &&
                                  finite(sample.gps_longitude_deg)));
}

bool ARINC429SensorInputAdapter::recordAcceptedSensorSample(
    const ap::SensorData& sample) {
    const auto now = std::chrono::steady_clock::now();
    if (!isCompleteFreshSensorSample(sample, now)) {
        return false;
    }
    return recordAcceptedMeasurement(sample.fusion_metadata.source_id, sample.timestamp);
}

bool ARINC429SensorInputAdapter::recordAcceptedPublishedState(
    const ap::AircraftStatePublication& publication,
    const std::vector<ap::SensorData>& channel_data) {
    const auto now = std::chrono::steady_clock::now();
    const auto& state = publication.state;
    const auto& metadata = publication.metadata;
    if (publication.sequence_number == 0 || publication.published_at < state.timestamp ||
        publication.published_at > now || metadata.fusion_time != state.timestamp ||
        metadata.contributing_sources.empty() ||
        !ap::AircraftStatePublisher::isFreshForControl(state, now) ||
        !ap::AircraftStatePublisher::isValidPublication(state, metadata) ||
        metadata.quality_factor <= 0.0 || metadata.confidence <= 0.0 ||
        !ap::AircraftStatePublisher::hasValidCriticalSensors(state)) {
        return false;
    }

    for (const auto& source_id : metadata.contributing_sources) {
        const auto source = std::find_if(channel_data.begin(), channel_data.end(),
            [&source_id](const ap::SensorData& sample) {
                return sample.fusion_metadata.source_id == source_id;
            });
        if (source == channel_data.end() ||
            ap::AircraftStatePublisher::validateControlSource(*source, source_id, now) !=
                StatusCode::OK) {
            return false;
        }
    }

    return recordAcceptedMeasurement("FUSED_PUBLICATION", state.timestamp);
}

bool ARINC429SensorInputAdapter::recordAcceptedMeasurement(
    const std::string& source_id,
    ap::TimePoint measurement_time) {
    if (source_id.empty() || measurement_time == ap::TimePoint{}) {
        return false;
    }

    const auto accepted_at = std::chrono::steady_clock::now();
    if (measurement_time > accepted_at ||
        measurement_time <= accepted_at - ap::FlightControlComputer::maximum_publication_age) {
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(history_mutex_);
        if (last_accepted_measurement_time_ != ap::TimePoint{} &&
            measurement_time <= last_accepted_measurement_time_) {
            return false;
        }

        last_accepted_measurement_time_ = measurement_time;
        if (first_fcc_update_ == std::chrono::steady_clock::time_point{}) {
            first_fcc_update_ = accepted_at;
        }
        last_fcc_update_ = accepted_at;
        if (config_.max_rate_history_samples > 0) {
            if (update_history_.size() >= config_.max_rate_history_samples) {
                update_history_.erase(update_history_.begin());
            }
            update_history_.push_back(accepted_at);
        }
        total_fcc_updates_.fetch_add(1);
    }

    calculateUpdateRate();
    return true;
}

void ARINC429SensorInputAdapter::checkComplianceStatus() {
    auto status = getComplianceStatus();

    std::lock_guard<std::mutex> lock(callback_mutex_);
    if (compliance_callback_) {
        compliance_callback_(status);
    }
}

bool ARINC429SensorInputAdapter::isWordValid(const ARINC429Word& word) const {
    // Transport accepts functional tests for diagnostics. Operational inputs require normal status.
    return word.getSSM() == static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION) &&
           word.isValid();
}

ap::SensorData ARINC429SensorInputAdapter::assembleSensorData() const {
    std::lock_guard<std::mutex> lock(sensor_data_mutex_);
    return fuseSensorMappingsLocked().sensor_data;
}

bool ARINC429SensorInputAdapter::isAirDataLabel(uint8_t label) {
    return label >= 200 && label <= 219;
}

bool ARINC429SensorInputAdapter::isAHRSLabel(uint8_t label) {
    return label >= static_cast<uint8_t>(ARINC429Label::PITCH_ANGLE) &&
           label <= static_cast<uint8_t>(ARINC429Label::BODY_NORMAL_ACCEL);
}

bool ARINC429SensorInputAdapter::isNavigationLabel(uint8_t label) {
    return label >= 100 && label <= 119;
}

bool ARINC429SensorInputAdapter::isCriticalLabel(uint8_t label) {
    return label == static_cast<uint8_t>(ARINC429Label::COMPUTED_AIRSPEED) ||
           label == static_cast<uint8_t>(ARINC429Label::BAROMETRIC_ALTITUDE) ||
           label == static_cast<uint8_t>(ARINC429Label::PITCH_ANGLE) ||
           label == static_cast<uint8_t>(ARINC429Label::ROLL_ANGLE) ||
           label == static_cast<uint8_t>(ARINC429Label::ANGLE_OF_ATTACK);
}

std::unique_ptr<ARINC429SensorInputAdapter>
ARINC429SensorInputAdapterFactory::createSingleChannel() {
    ARINC429SensorInputAdapter::Config config;
    config.minimum_update_rate_hz = 50.0;
    config.enable_rate_monitoring = true;
    config.enable_data_validation = true;
    config.enable_redundancy_voting = false;
    return std::make_unique<ARINC429SensorInputAdapter>(config);
}

std::unique_ptr<ARINC429SensorInputAdapter>
ARINC429SensorInputAdapterFactory::createDualRedundant() {
    return createDualRedundant({});
}

std::unique_ptr<ARINC429SensorInputAdapter>
ARINC429SensorInputAdapterFactory::createDualRedundant(
    const std::vector<std::string>& source_priority,
    AircraftConfigurationStatusFormat configuration_status_format) {
    ARINC429SensorInputAdapter::Config config;
    config.minimum_update_rate_hz = 50.0;
    config.enable_rate_monitoring = true;
    config.enable_data_validation = true;
    config.enable_redundancy_voting = true;
    config.require_redundant_sources = true;
    config.stale_data_timeout = std::chrono::milliseconds{50};
    config.aircraft_configuration_status_format = configuration_status_format;
    config.authoritative_source_priority = source_priority;
    return std::make_unique<ARINC429SensorInputAdapter>(config);
}

std::unique_ptr<ARINC429SensorInputAdapter>
ARINC429SensorInputAdapterFactory::create(
    const ARINC429SensorInputAdapter::Config& config) {
    return std::make_unique<ARINC429SensorInputAdapter>(config);
}

std::unique_ptr<ARINC429SensorInputAdapter>
ARINC429SensorInputAdapterFactory::createHighAvailability() {
    ARINC429SensorInputAdapter::Config config;
    config.minimum_update_rate_hz = 100.0;
    config.enable_rate_monitoring = true;
    config.enable_data_validation = true;
    config.enable_redundancy_voting = true;
    config.require_redundant_sources = true;
    config.stale_data_timeout = std::chrono::milliseconds{25};
    config.max_rate_history_samples = 2000;
    return std::make_unique<ARINC429SensorInputAdapter>(config);
}

} // namespace avionics
