#include "sps_sensor_fusion_interface.h"
#include "data_fusion.h"
#include <array>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>

namespace ap {

namespace {

constexpr double MIN_VALID_AOA_DEG = -20.0;
constexpr double MAX_VALID_AOA_DEG = 40.0;
constexpr double MIN_AOA_FALLBACK_AIRSPEED_KTS = 20.0;
constexpr double KNOTS_TO_METERS_PER_SECOND = 0.514444;
constexpr double FEET_PER_MINUTE_TO_METERS_PER_SECOND = 0.00508;
constexpr double RADIANS_TO_DEGREES = 180.0 / M_PI;
constexpr const char* UNKNOWN_AOA_SENSOR_ID = "AOA_SENSOR_ID_UNKNOWN";

std::string aoaSensorIdentity(const std::string& sensor_id) {
    return sensor_id.empty() ? UNKNOWN_AOA_SENSOR_ID : sensor_id;
}

bool hasDistinctValidPhysicalAoASensors(const SensorStatus& status) {
    return status.countValidPhysicalAoASensors() > 1;
}

bool isValidAoAValue(double value) {
    return std::isfinite(value) &&
           value >= MIN_VALID_AOA_DEG &&
           value <= MAX_VALID_AOA_DEG;
}

double clampQuality(double quality) {
    if (!std::isfinite(quality)) {
        return 0.0;
    }
    return std::max(0.0, std::min(1.0, quality));
}

bool isPhysicalAoASource(SPSSensorSource source) {
    return source == SPSSensorSource::PRIMARY ||
           source == SPSSensorSource::SECONDARY ||
           source == SPSSensorSource::TERTIARY;
}

bool isAoAFallbackSource(SPSSensorSource source) {
    return source == SPSSensorSource::BACKUP_COMPUTED ||
           source == SPSSensorSource::ANALYTICAL_MODEL ||
           source == SPSSensorSource::KALMAN_FILTERED;
}

bool isUsableAoAChannel(const SPSSensorChannelData& channel) {
    return channel.is_valid &&
           channel.health != SensorHealth::FAILED &&
           std::isfinite(channel.filtered_value) &&
           isValidAoAValue(channel.filtered_value) &&
           channel.quality_factor > 0.0;
}

int countValidPhysicalAoAChannels(
    const std::vector<SPSSensorChannelData>& channels) {
    std::vector<std::string> valid_sensor_ids;
    bool unknown_sensor_valid = false;
    for (const auto& channel : channels) {
        if (!isPhysicalAoASource(channel.source_type) ||
            channel.health != SensorHealth::HEALTHY ||
            !isUsableAoAChannel(channel)) {
            continue;
        }

        if (channel.sensor_id.empty() ||
            channel.sensor_id == UNKNOWN_AOA_SENSOR_ID) {
            unknown_sensor_valid = true;
        } else if (std::find(valid_sensor_ids.begin(), valid_sensor_ids.end(),
                             channel.sensor_id) == valid_sensor_ids.end()) {
            valid_sensor_ids.push_back(channel.sensor_id);
        }
    }
    return valid_sensor_ids.empty() && unknown_sensor_valid
               ? 1
               : static_cast<int>(valid_sensor_ids.size());
}

bool isUsableChannel(const SPSSensorChannelData& channel) {
    return channel.is_valid &&
           channel.health != SensorHealth::FAILED &&
           std::isfinite(channel.filtered_value) &&
           channel.quality_factor > 0.0;
}

const SPSSensorChannelData* findAoAChannel(
    const std::vector<SPSSensorChannelData>& channels,
    SPSSensorSource source) {
    for (const auto& channel : channels) {
        if (channel.source_type == source && isUsableAoAChannel(channel)) {
            return &channel;
        }
    }
    return nullptr;
}

}

SPSSensorFusionProvider::SPSSensorFusionProvider()
    : initialized_(false),
      operational_mode_("NOT_INITIALIZED"),
      kalman_filter_(nullptr) {

    // Initialize voting algorithms with default configuration
    aoa_voting_ = std::make_unique<SensorVotingAlgorithms>();
    airspeed_voting_ = std::make_unique<SensorVotingAlgorithms>();

    // Initialize fused data with defaults
    fused_data_ = SPSFusedSensorData();
    fused_data_.aoa_source = SPSSensorSource::UNKNOWN;
    fused_data_.airspeed_source = SPSSensorSource::UNKNOWN;
    fused_data_.pitch_rate_source = SPSSensorSource::UNKNOWN;
    fused_data_.overall_confidence = 0.0;
    fused_data_.meets_sps_requirements = false;

    // Initialize voting results
    aoa_voting_result_ = SensorVotingAlgorithms::VotingResult();
    airspeed_voting_result_ = SensorVotingAlgorithms::VotingResult();

    // Initialize performance metrics
    performance_metrics_["total_updates"] = 0;
    performance_metrics_["avg_update_latency_ms"] = 0.0;
    performance_metrics_["max_update_latency_ms"] = 0.0;
    performance_metrics_["contract_violations"] = 0;
    performance_metrics_["degraded_mode_entries"] = 0;
    performance_metrics_["backup_activations"] = 0;
    performance_metrics_["aoa_fallback_activations"] = 0;

    last_update_time_ = std::chrono::steady_clock::now();
}

SPSSensorFusionProvider::~SPSSensorFusionProvider() = default;

StatusCode SPSSensorFusionProvider::initialize(const SPSSensorFusionContract& contract) {
    std::lock_guard<std::mutex> lock(mutex_);

    contract_ = contract;

    // Configure AoA voting algorithm
    SensorVotingAlgorithms::VotingConfiguration aoa_config;
    aoa_config.threshold_percent = contract.voting_threshold_percent;
    aoa_config.min_valid_sensors = contract.min_aoa_sensors_required;
    aoa_config.min_confidence_required = contract.min_confidence_threshold;
    aoa_config.enable_adaptive_thresholds = true;
    aoa_config.enable_fault_accommodation = true;
    aoa_config.enable_analytical_backup = contract.require_analytical_backup;
    aoa_config.time_consistency_window_ms = contract.max_data_age_ms;

    StatusCode status = aoa_voting_->initialize(aoa_config);
    if (status != StatusCode::OK) {
        std::cout << "SPSSensorFusionProvider: Failed to initialize AoA voting" << std::endl;
        return status;
    }

    // Configure airspeed voting algorithm
    SensorVotingAlgorithms::VotingConfiguration airspeed_config;
    airspeed_config.threshold_percent = contract.voting_threshold_percent;
    airspeed_config.min_valid_sensors = contract.min_airspeed_sensors_required;
    airspeed_config.min_confidence_required = contract.min_confidence_threshold;
    airspeed_config.enable_adaptive_thresholds = true;
    airspeed_config.enable_fault_accommodation = true;
    airspeed_config.enable_analytical_backup = contract.require_analytical_backup;
    airspeed_config.time_consistency_window_ms = contract.max_data_age_ms;

    status = airspeed_voting_->initialize(airspeed_config);
    if (status != StatusCode::OK) {
        std::cout << "SPSSensorFusionProvider: Failed to initialize airspeed voting" << std::endl;
        return status;
    }

    // Reserve space for sensor channels
    aoa_channels_.reserve(6);      // Up to 6 AoA sources
    airspeed_channels_.reserve(3); // Up to 3 airspeed sources
    pitch_rate_channels_.reserve(2); // Up to 2 pitch rate sources

    // Reserve history buffer
    fusion_history_.reserve(MAX_HISTORY_SIZE);

    initialized_ = true;
    operational_mode_ = "NORMAL";

    std::cout << "SPSSensorFusionProvider: Initialized with contract requiring "
              << contract.min_aoa_sensors_required << " AoA sensors, "
              << contract.min_airspeed_sensors_required << " airspeed sensors" << std::endl;

    return StatusCode::OK;
}

SPSSensorFusionContract SPSSensorFusionProvider::getContract() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return contract_;
}

StatusCode SPSSensorFusionProvider::updateContract(const SPSSensorFusionContract& contract) {
    std::lock_guard<std::mutex> lock(mutex_);
    contract_ = contract;

    // Reconfigure voting algorithms
    SensorVotingAlgorithms::VotingConfiguration config;
    config.threshold_percent = contract.voting_threshold_percent;
    config.min_valid_sensors = contract.min_aoa_sensors_required;
    config.min_confidence_required = contract.min_confidence_threshold;

    StatusCode status = aoa_voting_->initialize(config);
    if (status != StatusCode::OK) {
        return status;
    }

    config.min_valid_sensors = contract.min_airspeed_sensors_required;
    return airspeed_voting_->initialize(config);
}

SPSContractValidationResult SPSSensorFusionProvider::validateContract() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return validateContractUnlocked();
}

SPSContractValidationResult SPSSensorFusionProvider::validateContractUnlocked() const {

    SPSContractValidationResult result;
    result.validation_time = std::chrono::steady_clock::now();
    result.contract_satisfied = true;
    result.compliance_score = 1.0;

    checkContractViolations(result);

    return result;
}

bool SPSSensorFusionProvider::checkContractViolations(SPSContractValidationResult& result) const {
    const int valid_aoa_count = countValidPhysicalAoAChannels(aoa_channels_);
    if (valid_aoa_count < contract_.min_aoa_sensors_required) {
        result.violations.push_back("Insufficient valid AoA sensors: " +
            std::to_string(valid_aoa_count) + "/" +
            std::to_string(contract_.min_aoa_sensors_required));
        result.contract_satisfied = false;
        result.compliance_score -= 0.3;
    }

    // Check airspeed sensor count
    int valid_airspeed_count = 0;
    for (const auto& channel : airspeed_channels_) {
        if (channel.is_valid && channel.health == SensorHealth::HEALTHY) {
            valid_airspeed_count++;
        }
    }
    if (valid_airspeed_count < contract_.min_airspeed_sensors_required) {
        result.violations.push_back("Insufficient valid airspeed sensors: " +
            std::to_string(valid_airspeed_count) + "/" +
            std::to_string(contract_.min_airspeed_sensors_required));
        result.contract_satisfied = false;
        result.compliance_score -= 0.2;
    }

    // Check AoA uncertainty
    if (fused_data_.aoa_uncertainty_deg > contract_.max_aoa_uncertainty_deg) {
        result.violations.push_back("AoA uncertainty exceeds limit: " +
            std::to_string(fused_data_.aoa_uncertainty_deg) + " > " +
            std::to_string(contract_.max_aoa_uncertainty_deg));
        result.contract_satisfied = false;
        result.compliance_score -= 0.15;
    }

    // Check airspeed uncertainty
    if (fused_data_.airspeed_uncertainty_kts > contract_.max_airspeed_uncertainty_kts) {
        result.violations.push_back("Airspeed uncertainty exceeds limit: " +
            std::to_string(fused_data_.airspeed_uncertainty_kts) + " > " +
            std::to_string(contract_.max_airspeed_uncertainty_kts));
        result.contract_satisfied = false;
        result.compliance_score -= 0.15;
    }

    // Check data latency
    if (fused_data_.fusion_latency_ms > contract_.max_sensor_latency_ms) {
        result.warnings.push_back("Fusion latency exceeds target: " +
            std::to_string(fused_data_.fusion_latency_ms) + " > " +
            std::to_string(contract_.max_sensor_latency_ms));
        result.compliance_score -= 0.1;
    }

    // Check overall confidence
    if (fused_data_.overall_confidence < contract_.min_confidence_threshold) {
        result.violations.push_back("Overall confidence below threshold: " +
            std::to_string(fused_data_.overall_confidence) + " < " +
            std::to_string(contract_.min_confidence_threshold));
        result.contract_satisfied = false;
        result.compliance_score -= 0.2;
    }

    // Check pitch rate availability if required
    if (contract_.require_pitch_rate && pitch_rate_channels_.empty()) {
        result.violations.push_back("Pitch rate data required but not available");
        result.contract_satisfied = false;
        result.compliance_score -= 0.1;
    }

    // Ensure compliance score stays in valid range
    result.compliance_score = std::max(0.0, std::min(1.0, result.compliance_score));

    return result.contract_satisfied;
}

SPSFusedSensorData SPSSensorFusionProvider::getFusedData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fused_data_;
}

StatusCode SPSSensorFusionProvider::update(const SensorData& sensor_data) {
    SensorStatus default_status = sensor_data.state.sensor_status;
    const bool has_explicit_aoa_reading =
        default_status.aoa_primary_reading_available ||
        default_status.aoa_secondary_reading_available ||
        default_status.aoa_tertiary_reading_available;
    if (has_explicit_aoa_reading) {
        default_status.aoa_primary_valid =
            default_status.aoa_primary_valid &&
            default_status.aoa_primary_reading_available;
        default_status.aoa_secondary_valid =
            default_status.aoa_secondary_valid &&
            default_status.aoa_secondary_reading_available;
        default_status.aoa_tertiary_valid =
            default_status.aoa_tertiary_valid &&
            default_status.aoa_tertiary_reading_available;
    } else {
        const int declared_physical_aoa_count =
            static_cast<int>(default_status.aoa_primary_valid) +
            static_cast<int>(default_status.aoa_secondary_valid) +
            static_cast<int>(default_status.aoa_tertiary_valid);

        if ((declared_physical_aoa_count > 1 &&
             !hasDistinctValidPhysicalAoASensors(default_status)) ||
            declared_physical_aoa_count == 0) {
            default_status.aoa_primary_valid = false;
            default_status.aoa_secondary_valid = false;
            default_status.aoa_tertiary_valid = false;
            if (sensor_data.aoa_valid && isValidAoAValue(sensor_data.aoa_deg)) {
                // A single aggregate AoA input is usable in degraded mode, but
                // cannot satisfy a contract that requires independent probes.
                default_status.aoa_primary_valid = true;
                default_status.aoa_primary_deg = sensor_data.aoa_deg;
                default_status.aoa_primary_reading_available = true;
            }
        }
    }
    default_status.airspeed_primary_valid = true;
    default_status.airspeed_secondary_valid = true;
    if (!std::isfinite(sensor_data.airspeed_knots) || sensor_data.airspeed_knots <= 0.0) {
        default_status.airspeed_primary_valid = std::isfinite(sensor_data.state.airspeed) &&
                                                sensor_data.state.airspeed > 0.0;
        default_status.airspeed_secondary_valid = default_status.airspeed_primary_valid;
    }
    default_status.updateAggregateStatus();

    return updateWithStatus(sensor_data, default_status);
}

StatusCode SPSSensorFusionProvider::updateWithStatus(const SensorData& sensor_data,
                                                      const SensorStatus& sensor_status) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto update_start = std::chrono::steady_clock::now();
    const SPSSensorSource previous_aoa_source = fused_data_.aoa_source;

    // Update individual sensor channels
    updateAoAChannels(sensor_data, sensor_status);
    updateAirspeedChannels(sensor_data, sensor_status);
    updatePitchRateChannels(sensor_data);

    // Perform sensor selection with provenance tracking
    selection_decisions_["aoa"] = performAoASelection();
    selection_decisions_["airspeed"] = performAirspeedSelection();

    // Compute fused values
    computeFusedValues();

    // Update timing
    auto update_end = std::chrono::steady_clock::now();
    double update_duration_ms = std::chrono::duration<double, std::milli>(
        update_end - update_start).count();
    fused_data_.fusion_latency_ms = update_duration_ms;
    fused_data_.fusion_time = update_end;

    // Update performance metrics
    updatePerformanceMetrics(update_duration_ms);

    // Validate contract and handle violations
    SPSContractValidationResult validation = validateContractUnlocked();
    if (!validation.contract_satisfied) {
        performance_metrics_["contract_violations"]++;

        // Notify violation callbacks
        for (const auto& callback : violation_callbacks_) {
            callback(validation);
        }
    }

    // Update operational mode based on sensor availability
    int valid_aoa = fused_data_.valid_aoa_sensor_count;
    int valid_airspeed = fused_data_.valid_airspeed_sensor_count;

    if (valid_aoa >= contract_.min_aoa_sensors_required &&
        valid_airspeed >= contract_.min_airspeed_sensors_required) {
        operational_mode_ = "NORMAL";
        fused_data_.degraded_mode = false;
    } else if (valid_aoa >= 1 || valid_airspeed >= 1) {
        if (operational_mode_ != "DEGRADED") {
            performance_metrics_["degraded_mode_entries"]++;
        }
        operational_mode_ = "DEGRADED";
        fused_data_.degraded_mode = true;
        fused_data_.degradation_reason = "Insufficient sensor redundancy";
    } else {
        if (operational_mode_ != "BACKUP") {
            performance_metrics_["backup_activations"]++;
        }
        operational_mode_ = "BACKUP";
        fused_data_.degraded_mode = true;
        fused_data_.degradation_reason = "All primary sensors failed, using backup";
    }

    if (isAoAFallbackSource(fused_data_.aoa_source) &&
        fused_data_.aoa_source != previous_aoa_source) {
        performance_metrics_["aoa_fallback_activations"]++;
    }

    // Add to history
    addToHistory();

    // Notify update callbacks
    notifyCallbacks();

    last_update_time_ = update_end;

    return StatusCode::OK;
}

void SPSSensorFusionProvider::updateAoAChannels(const SensorData& sensor_data,
                                                  const SensorStatus& sensor_status) {
    aoa_channels_.clear();
    auto now = std::chrono::steady_clock::now();

    const auto addPhysicalChannel = [this, now](
        const std::string& sensor_id,
        SPSSensorSource source_type,
        double value,
        bool declared_valid,
        double quality_factor,
        TimePoint timestamp) {
        SPSSensorChannelData channel;
        channel.sensor_id = sensor_id;
        channel.source_type = source_type;
        channel.raw_value = value;
        channel.filtered_value = value;
        channel.uncertainty = 0.5;
        channel.quality_factor = clampQuality(quality_factor);
        const bool fresh = isFreshSPSSensorTimestamp(
            timestamp, now, contract_.max_data_age_ms);
        channel.is_valid = declared_valid &&
                           fresh &&
                           isValidAoAValue(value) &&
                           channel.quality_factor > 0.0;
        channel.health = channel.is_valid ? SensorHealth::HEALTHY : SensorHealth::FAILED;
        channel.contributed_to_fusion = false;
        channel.timestamp = timestamp == TimePoint{} ? now : timestamp;
        channel.latency_ms = 0.0;
        aoa_channels_.push_back(channel);
    };

    // Primary AoA sensor
    addPhysicalChannel(aoaSensorIdentity(sensor_status.aoa_primary_sensor_id),
                       SPSSensorSource::PRIMARY,
                       sensor_status.aoa_primary_deg,
                       sensor_status.aoa_primary_valid,
                       sensor_status.aoa_primary_quality,
                       sensor_status.aoa_primary_timestamp);

    // Secondary AoA sensor
    addPhysicalChannel(aoaSensorIdentity(sensor_status.aoa_secondary_sensor_id),
                       SPSSensorSource::SECONDARY,
                       sensor_status.aoa_secondary_deg,
                       sensor_status.aoa_secondary_valid,
                       sensor_status.aoa_secondary_quality,
                       sensor_status.aoa_secondary_timestamp);

    // Tertiary AoA sensor (if available)
    if (sensor_status.aoa_tertiary_valid || sensor_status.aoa_tertiary_quality > 0.0) {
        addPhysicalChannel(aoaSensorIdentity(sensor_status.aoa_tertiary_sensor_id),
                           SPSSensorSource::TERTIARY,
                           sensor_status.aoa_tertiary_deg,
                           sensor_status.aoa_tertiary_valid,
                           sensor_status.aoa_tertiary_quality,
                           sensor_status.aoa_tertiary_timestamp);
    }

    // Computed AoA supplied by the sensor interface
    if (sensor_status.aoa_computed_valid) {
        SPSSensorChannelData computed;
        computed.sensor_id = "AOA_COMPUTED";
        computed.source_type = SPSSensorSource::BACKUP_COMPUTED;
        computed.raw_value = sensor_status.aoa_computed_deg;
        computed.filtered_value = sensor_status.aoa_computed_deg;
        computed.uncertainty = 1.0;
        computed.quality_factor = 0.8;
        computed.is_valid = isValidAoAValue(computed.filtered_value);
        computed.health = computed.is_valid ? SensorHealth::DEGRADED : SensorHealth::FAILED;
        computed.contributed_to_fusion = false;
        computed.timestamp = now;
        computed.latency_ms = 0.0;
        aoa_channels_.push_back(computed);
    }

    // Derive an independent AoA estimate from attitude, vertical speed, and airspeed
    const double airspeed_kts =
        std::isfinite(sensor_data.airspeed_knots) && sensor_data.airspeed_knots > 0.0
            ? sensor_data.airspeed_knots
            : sensor_data.state.airspeed;
    const double pitch_deg = sensor_data.state.attitude.pitch;
    const double vertical_speed_fpm = sensor_data.state.vertical_speed;

    if (std::isfinite(airspeed_kts) &&
        airspeed_kts >= MIN_AOA_FALLBACK_AIRSPEED_KTS &&
        std::isfinite(pitch_deg) &&
        std::isfinite(vertical_speed_fpm)) {
        const double airspeed_mps = airspeed_kts * KNOTS_TO_METERS_PER_SECOND;
        const double vertical_speed_mps =
            vertical_speed_fpm * FEET_PER_MINUTE_TO_METERS_PER_SECOND;
        const double flight_path_angle_deg =
            std::atan2(vertical_speed_mps, airspeed_mps) * RADIANS_TO_DEGREES;
        const double analytical_aoa = pitch_deg - flight_path_angle_deg;

        if (isValidAoAValue(analytical_aoa)) {
            SPSSensorChannelData analytical;
            analytical.sensor_id = "AOA_ANALYTICAL";
            analytical.source_type = SPSSensorSource::ANALYTICAL_MODEL;
            analytical.raw_value = analytical_aoa;
            analytical.filtered_value = analytical_aoa;
            analytical.uncertainty = 1.0;
            analytical.health = SensorHealth::DEGRADED;
            analytical.quality_factor =
                (sensor_data.airspeed_valid && sensor_data.attitude_valid) ? 0.85 : 0.8;
            analytical.is_valid = true;
            analytical.contributed_to_fusion = false;
            analytical.timestamp = now;
            analytical.latency_ms = 0.0;
            aoa_channels_.push_back(analytical);
        }
    }

    // Use the Kalman filtered value only when the input is explicitly valid
    if (kalman_filter_ != nullptr && sensor_data.aoa_valid &&
        isValidAoAValue(sensor_data.aoa_deg)) {
        SPSSensorChannelData kalman;
        kalman.sensor_id = "AOA_KALMAN";
        kalman.source_type = SPSSensorSource::KALMAN_FILTERED;
        kalman.raw_value = sensor_data.aoa_deg;
        kalman.filtered_value = sensor_data.aoa_deg;
        kalman.uncertainty = 0.3;
        kalman.health = SensorHealth::HEALTHY;
        kalman.quality_factor = 0.95;
        kalman.is_valid = true;
        kalman.contributed_to_fusion = false;
        kalman.timestamp = now;
        kalman.latency_ms = 0.0;
        aoa_channels_.push_back(kalman);
    }
}

void SPSSensorFusionProvider::updateAirspeedChannels(const SensorData& sensor_data,
                                                       const SensorStatus& sensor_status) {
    airspeed_channels_.clear();
    auto now = std::chrono::steady_clock::now();
    const auto resolveAirspeed = [&sensor_data](double channel_value) {
        if (!std::isnan(channel_value)) {
            return channel_value;
        }
        if (std::isfinite(sensor_data.airspeed_knots) &&
            sensor_data.airspeed_knots > 0.0) {
            return sensor_data.airspeed_knots;
        }
        return sensor_data.state.airspeed;
    };

    // Primary airspeed
    SPSSensorChannelData primary;
    primary.sensor_id = "AIRSPEED_PRIMARY";
    primary.source_type = SPSSensorSource::PRIMARY;
    primary.raw_value = resolveAirspeed(sensor_status.airspeed_primary_kts);
    primary.filtered_value = primary.raw_value;
    primary.uncertainty = 2.0;  // Default uncertainty in knots
    primary.is_valid = sensor_status.airspeed_primary_valid &&
                       std::isfinite(primary.filtered_value) &&
                       primary.filtered_value > 0.0;
    primary.health = primary.is_valid ? SensorHealth::HEALTHY : SensorHealth::FAILED;
    primary.quality_factor = primary.is_valid ? 1.0 : 0.0;
    primary.contributed_to_fusion = false;
    primary.timestamp = now;
    primary.latency_ms = 0.0;
    airspeed_channels_.push_back(primary);

    // Secondary airspeed
    SPSSensorChannelData secondary;
    secondary.sensor_id = "AIRSPEED_SECONDARY";
    secondary.source_type = SPSSensorSource::SECONDARY;
    secondary.raw_value = resolveAirspeed(sensor_status.airspeed_secondary_kts);
    secondary.filtered_value = secondary.raw_value;
    secondary.uncertainty = 2.0;
    secondary.is_valid = sensor_status.airspeed_secondary_valid &&
                         std::isfinite(secondary.filtered_value) &&
                         secondary.filtered_value > 0.0;
    secondary.health = secondary.is_valid ? SensorHealth::HEALTHY : SensorHealth::FAILED;
    secondary.quality_factor = secondary.is_valid ? 1.0 : 0.0;
    secondary.contributed_to_fusion = false;
    secondary.timestamp = now;
    secondary.latency_ms = 0.0;
    airspeed_channels_.push_back(secondary);

    // Standby airspeed
    if (sensor_status.hasValidStandbyAirspeed()) {
        SPSSensorChannelData standby;
        standby.sensor_id = "AIRSPEED_STANDBY";
        standby.source_type = SPSSensorSource::TERTIARY;
        standby.raw_value = resolveAirspeed(sensor_status.airspeed_standby_kts);
        standby.filtered_value = standby.raw_value;
        standby.uncertainty = 3.0;  // Higher uncertainty for standby
        standby.is_valid = std::isfinite(standby.filtered_value) &&
                           standby.filtered_value > 0.0;
        standby.health = standby.is_valid ? SensorHealth::HEALTHY : SensorHealth::FAILED;
        standby.quality_factor = standby.is_valid ? 0.8 : 0.0;  // Lower quality for standby
        standby.contributed_to_fusion = false;
        standby.timestamp = now;
        standby.latency_ms = 0.0;
        airspeed_channels_.push_back(standby);
    }
}

void SPSSensorFusionProvider::updatePitchRateChannels(const SensorData& sensor_data) {
    pitch_rate_channels_.clear();
    auto now = std::chrono::steady_clock::now();

    // Primary pitch rate (from IMU)
    SPSSensorChannelData primary;
    primary.sensor_id = "PITCH_RATE_PRIMARY";
    primary.source_type = SPSSensorSource::PRIMARY;
    primary.raw_value = sensor_data.state.pitch_rate;
    primary.filtered_value = sensor_data.state.pitch_rate;
    primary.uncertainty = 0.5;  // deg/s
    primary.health = SensorHealth::HEALTHY;  // Assume valid unless we have explicit status
    primary.quality_factor = 1.0;
    primary.is_valid = true;
    primary.contributed_to_fusion = true;
    primary.timestamp = now;
    primary.latency_ms = 0.0;
    pitch_rate_channels_.push_back(primary);
}

SPSSensorSelectionDecision SPSSensorFusionProvider::performAoASelection() {
    SPSSensorSelectionDecision decision{};
    decision.decision_time = std::chrono::steady_clock::now();
    decision.forced_selection = false;
    decision.selected_source = SPSSensorSource::UNKNOWN;
    decision.selection_confidence = 0.0;

    aoa_voting_result_ = SensorVotingAlgorithms::VotingResult();

    // Check for forced selection
    auto forced_it = forced_selections_.find("aoa");
    if (forced_it != forced_selections_.end()) {
        decision.forced_selection = true;
        const auto* forced_channel = findAoAChannel(aoa_channels_, forced_it->second.first);
        if (forced_channel != nullptr) {
            decision.selected_source = forced_it->second.first;
            decision.selection_reason = "Forced: " + forced_it->second.second;
            decision.selection_confidence = std::min(0.8, forced_channel->quality_factor);
            bool source_marked = false;
            for (auto& channel : aoa_channels_) {
                channel.contributed_to_fusion =
                    !source_marked && &channel == forced_channel;
                source_marked = source_marked || channel.contributed_to_fusion;
            }
            return decision;
        }

        decision.selection_reason = "Forced AoA source is unavailable or invalid";
        decision.rejected_sources.push_back(forced_it->second.first);
        decision.rejection_reasons.push_back("Source failed validation");
        return decision;
    }

    // Only independent physical probes participate in the physical vote
    std::vector<SensorMeasurement> measurements;
    std::vector<std::string> used_sensor_ids;
    const bool has_identified_physical_sensor = std::any_of(
        aoa_channels_.begin(), aoa_channels_.end(), [](const auto& channel) {
            return isPhysicalAoASource(channel.source_type) &&
                   isUsableAoAChannel(channel) &&
                   !channel.sensor_id.empty() &&
                   channel.sensor_id != UNKNOWN_AOA_SENSOR_ID;
        });
    for (auto& channel : aoa_channels_) {
        if (isPhysicalAoASource(channel.source_type) && isUsableAoAChannel(channel)) {
            const std::string identity = aoaSensorIdentity(channel.sensor_id);
            if (identity == UNKNOWN_AOA_SENSOR_ID &&
                (has_identified_physical_sensor || !used_sensor_ids.empty())) {
                continue;
            }
            if (std::find(used_sensor_ids.begin(), used_sensor_ids.end(), identity) !=
                used_sensor_ids.end()) {
                continue;
            }
            used_sensor_ids.push_back(identity);

            SensorMeasurement meas;
            meas.sensor_id = channel.sensor_id;
            meas.value = channel.filtered_value;
            meas.uncertainty = channel.uncertainty;
            meas.health = channel.health;
            meas.timestamp = channel.timestamp;
            meas.quality_factor = channel.quality_factor;
            meas.is_valid = channel.is_valid;
            measurements.push_back(meas);
        }
    }

    if (measurements.empty()) {
        const std::array<SPSSensorSource, 3> fallback_priority = {
            SPSSensorSource::BACKUP_COMPUTED,
            SPSSensorSource::ANALYTICAL_MODEL,
            SPSSensorSource::KALMAN_FILTERED
        };

        for (const auto source : fallback_priority) {
            const auto* fallback_channel = findAoAChannel(aoa_channels_, source);
            if (fallback_channel == nullptr) {
                continue;
            }

            decision.selected_source = source;
            decision.selection_reason =
                source == SPSSensorSource::BACKUP_COMPUTED
                    ? "Validated computed AoA fallback selected"
                    : source == SPSSensorSource::ANALYTICAL_MODEL
                        ? "Validated analytical AoA fallback selected"
                        : "Validated filtered AoA fallback selected";
            decision.selection_confidence = fallback_channel->quality_factor;
            for (auto& channel : aoa_channels_) {
                channel.contributed_to_fusion =
                    channel.sensor_id == fallback_channel->sensor_id;
            }
            return decision;
        }

        decision.selection_reason = "No validated AoA source available";
        return decision;
    }

    if (measurements.size() == 1) {
        // Single sensor mode
        decision.selected_source = SPSSensorSource::DEGRADED_SINGLE;
        decision.selection_reason = "Single physical AoA sensor operation";
        decision.selection_confidence = 1.0 - contract_.single_sensor_confidence_penalty;

        // Mark the single sensor as contributing
        bool source_marked = false;
        for (auto& channel : aoa_channels_) {
            if (!source_marked &&
                channel.sensor_id == measurements[0].sensor_id &&
                isPhysicalAoASource(channel.source_type) &&
                isUsableAoAChannel(channel)) {
                channel.contributed_to_fusion = true;
                source_marked = true;
            }
        }

        return decision;
    }

    // Perform voting based on available sensors
    if (measurements.size() >= 3) {
        // Use median select for triplex
        aoa_voting_result_ = aoa_voting_->medianSelectVoting(measurements);
        decision.selected_source = SPSSensorSource::VOTED_MEDIAN;
        decision.selection_reason = "Median select voting with " +
            std::to_string(measurements.size()) + " sensors";
    } else {
        // Use weighted average for duplex
        aoa_voting_result_ = aoa_voting_->weightedAverageVoting(measurements);
        decision.selected_source = SPSSensorSource::VOTED_AVERAGE;
        decision.selection_reason = "Weighted average voting with " +
            std::to_string(measurements.size()) + " sensors";
    }

    decision.selection_confidence = aoa_voting_result_.confidence;

    // Mark contributing sensors
    std::vector<std::string> marked_aoa_sensor_ids;
    for (auto& channel : aoa_channels_) {
        for (const auto& valid_sensor : aoa_voting_result_.valid_sensors) {
            if (channel.sensor_id == valid_sensor &&
                std::find(marked_aoa_sensor_ids.begin(),
                          marked_aoa_sensor_ids.end(), channel.sensor_id) ==
                    marked_aoa_sensor_ids.end()) {
                channel.contributed_to_fusion = true;
                marked_aoa_sensor_ids.push_back(channel.sensor_id);
                break;
            }
        }
    }

    // Record rejected sensors
    for (const auto& rejected : aoa_voting_result_.rejected_sensors) {
        decision.rejected_sources.push_back(determineSourceType(rejected));
        decision.rejection_reasons.push_back(aoa_voting_result_.rejection_reason);
    }

    return decision;
}

SPSSensorSelectionDecision SPSSensorFusionProvider::performAirspeedSelection() {
    SPSSensorSelectionDecision decision{};
    decision.decision_time = std::chrono::steady_clock::now();
    decision.forced_selection = false;
    decision.selected_source = SPSSensorSource::UNKNOWN;
    decision.selection_confidence = 0.0;

    airspeed_voting_result_ = SensorVotingAlgorithms::VotingResult();

    // Check for forced selection
    auto forced_it = forced_selections_.find("airspeed");
    if (forced_it != forced_selections_.end()) {
        decision.selected_source = forced_it->second.first;
        decision.selection_reason = "Forced: " + forced_it->second.second;
        decision.forced_selection = true;
        decision.selection_confidence = 0.8;
        return decision;
    }

    // Build measurement vector
    std::vector<SensorMeasurement> measurements;
    for (auto& channel : airspeed_channels_) {
        if (channel.is_valid && channel.health != SensorHealth::FAILED) {
            SensorMeasurement meas;
            meas.sensor_id = channel.sensor_id;
            meas.value = channel.raw_value;
            meas.uncertainty = channel.uncertainty;
            meas.health = channel.health;
            meas.timestamp = channel.timestamp;
            meas.quality_factor = channel.quality_factor;
            meas.is_valid = channel.is_valid;
            measurements.push_back(meas);
        }
    }

    if (measurements.empty()) {
        decision.selected_source = SPSSensorSource::UNKNOWN;
        decision.selection_reason = "No valid airspeed sensors available";
        decision.selection_confidence = 0.0;
        return decision;
    }

    if (measurements.size() == 1) {
        decision.selected_source = SPSSensorSource::DEGRADED_SINGLE;
        decision.selection_reason = "Single sensor operation";
        decision.selection_confidence = 1.0 - contract_.single_sensor_confidence_penalty;

        for (auto& channel : airspeed_channels_) {
            if (channel.sensor_id == measurements[0].sensor_id) {
                channel.contributed_to_fusion = true;
            }
        }

        return decision;
    }

    // Perform voting
    airspeed_voting_result_ = airspeed_voting_->weightedAverageVoting(measurements);
    decision.selected_source = SPSSensorSource::VOTED_AVERAGE;
    decision.selection_reason = "Weighted average voting with " +
        std::to_string(measurements.size()) + " sensors";
    decision.selection_confidence = airspeed_voting_result_.confidence;

    // Mark contributing sensors
    for (auto& channel : airspeed_channels_) {
        for (const auto& valid_sensor : airspeed_voting_result_.valid_sensors) {
            if (channel.sensor_id == valid_sensor) {
                channel.contributed_to_fusion = true;
            }
        }
    }

    return decision;
}

void SPSSensorFusionProvider::computeFusedValues() {
    const auto& aoa_decision = selection_decisions_["aoa"];
    fused_data_.aoa_selection = aoa_decision;
    fused_data_.aoa_channels = aoa_channels_;
    fused_data_.aoa_source = SPSSensorSource::UNKNOWN;
    fused_data_.aoa_uncertainty_deg = std::numeric_limits<double>::max();

    bool aoa_published = false;

    if ((aoa_decision.selected_source == SPSSensorSource::VOTED_MEDIAN ||
         aoa_decision.selected_source == SPSSensorSource::VOTED_AVERAGE ||
         aoa_decision.selected_source == SPSSensorSource::VOTED_MAJORITY) &&
        aoa_decision.selection_confidence > 0.0 &&
        !aoa_voting_result_.valid_sensors.empty() &&
        std::isfinite(aoa_voting_result_.voted_value)) {
        fused_data_.aoa_deg = aoa_voting_result_.voted_value;
        fused_data_.aoa_uncertainty_deg = aoa_voting_result_.uncertainty;
        fused_data_.aoa_source = aoa_decision.selected_source;
        aoa_published = true;
    } else if (aoa_decision.selected_source == SPSSensorSource::DEGRADED_SINGLE) {
        for (const auto& channel : aoa_channels_) {
            if (isPhysicalAoASource(channel.source_type) && isUsableAoAChannel(channel)) {
                fused_data_.aoa_deg = channel.filtered_value;
                fused_data_.aoa_uncertainty_deg = channel.uncertainty;
                fused_data_.aoa_source = SPSSensorSource::DEGRADED_SINGLE;
                aoa_published = true;
                break;
            }
        }
    } else if (isAoAFallbackSource(aoa_decision.selected_source) ||
               isPhysicalAoASource(aoa_decision.selected_source)) {
        const auto* selected_channel = findAoAChannel(
            aoa_channels_, aoa_decision.selected_source);
        if (selected_channel != nullptr) {
            fused_data_.aoa_deg = selected_channel->filtered_value;
            fused_data_.aoa_uncertainty_deg = selected_channel->uncertainty;
            fused_data_.aoa_source = aoa_decision.selected_source;
            aoa_published = true;
        }
    }

    if (!aoa_published) {
        fused_data_.aoa_deg = 0.0;
        fused_data_.aoa_selection.selected_source = SPSSensorSource::UNKNOWN;
        fused_data_.aoa_selection.selection_confidence = 0.0;
        fused_data_.aoa_selection.selection_reason = "No validated AoA source published";
    }

    const auto& airspeed_decision = selection_decisions_["airspeed"];
    fused_data_.airspeed_selection = airspeed_decision;
    fused_data_.airspeed_channels = airspeed_channels_;
    fused_data_.airspeed_source = SPSSensorSource::UNKNOWN;
    fused_data_.airspeed_uncertainty_kts = std::numeric_limits<double>::max();

    bool airspeed_published = false;

    if ((airspeed_decision.selected_source == SPSSensorSource::VOTED_AVERAGE ||
         airspeed_decision.selected_source == SPSSensorSource::VOTED_MEDIAN ||
         airspeed_decision.selected_source == SPSSensorSource::VOTED_MAJORITY) &&
        airspeed_decision.selection_confidence > 0.0 &&
        !airspeed_voting_result_.valid_sensors.empty() &&
        std::isfinite(airspeed_voting_result_.voted_value)) {
        fused_data_.airspeed_kts = airspeed_voting_result_.voted_value;
        fused_data_.airspeed_uncertainty_kts = airspeed_voting_result_.uncertainty;
        fused_data_.airspeed_source = airspeed_decision.selected_source;
        airspeed_published = true;
    } else if (airspeed_decision.selected_source == SPSSensorSource::DEGRADED_SINGLE) {
        for (const auto& channel : airspeed_channels_) {
            if (isUsableChannel(channel)) {
                fused_data_.airspeed_kts = channel.filtered_value;
                fused_data_.airspeed_uncertainty_kts = channel.uncertainty;
                fused_data_.airspeed_source = SPSSensorSource::DEGRADED_SINGLE;
                airspeed_published = true;
                break;
            }
        }
    }

    if (!airspeed_published) {
        fused_data_.airspeed_kts = 0.0;
        fused_data_.airspeed_selection.selected_source = SPSSensorSource::UNKNOWN;
        fused_data_.airspeed_selection.selection_confidence = 0.0;
    }

    // Compute pitch rate (simple for now, typically from IMU)
    if (!pitch_rate_channels_.empty()) {
        fused_data_.pitch_rate_deg_s = pitch_rate_channels_[0].filtered_value;
        fused_data_.pitch_rate_uncertainty_deg_s = pitch_rate_channels_[0].uncertainty;
        fused_data_.pitch_rate_source = SPSSensorSource::PRIMARY;
        fused_data_.pitch_rate_channels = pitch_rate_channels_;
    }

    fused_data_.valid_aoa_sensor_count =
        countValidPhysicalAoAChannels(aoa_channels_);

    fused_data_.valid_airspeed_sensor_count = 0;
    for (const auto& channel : airspeed_channels_) {
        if (channel.is_valid && channel.health == SensorHealth::HEALTHY) {
            fused_data_.valid_airspeed_sensor_count++;
        }
    }

    fused_data_.degraded_mode =
        fused_data_.aoa_source == SPSSensorSource::UNKNOWN ||
        isAoAFallbackSource(fused_data_.aoa_source) ||
        fused_data_.valid_aoa_sensor_count < contract_.min_aoa_sensors_required ||
        fused_data_.valid_airspeed_sensor_count < contract_.min_airspeed_sensors_required;

    // Compute overall confidence
    fused_data_.overall_confidence = computeOverallConfidence();

    // Determine if requirements are met
    fused_data_.meets_sps_requirements =
        (fused_data_.overall_confidence >= contract_.min_confidence_threshold) &&
        (fused_data_.aoa_uncertainty_deg <= contract_.max_aoa_uncertainty_deg) &&
        (fused_data_.valid_aoa_sensor_count >= contract_.min_aoa_sensors_required) &&
        (fused_data_.aoa_source != SPSSensorSource::UNKNOWN);

    // Generate quality assessment
    if (fused_data_.overall_confidence >= 0.9) {
        fused_data_.quality_assessment = "Excellent data quality with full redundancy";
    } else if (fused_data_.overall_confidence >= 0.7) {
        fused_data_.quality_assessment = "Good data quality with adequate redundancy";
    } else if (fused_data_.overall_confidence >= 0.5) {
        fused_data_.quality_assessment = "Marginal data quality, reduced redundancy";
    } else {
        fused_data_.quality_assessment = "Poor data quality, operating in degraded mode";
    }
}

double SPSSensorFusionProvider::computeOverallConfidence() const {
    double confidence = 1.0;

    const double aoa_confidence = fused_data_.aoa_source == SPSSensorSource::UNKNOWN
        ? 0.0
        : fused_data_.aoa_selection.selection_confidence;
    if (aoa_confidence > 0.0) {
        confidence *= aoa_confidence;
    } else {
        confidence = 0.0;
    }

    const double airspeed_confidence = fused_data_.airspeed_source == SPSSensorSource::UNKNOWN
        ? 0.0
        : fused_data_.airspeed_selection.selection_confidence;
    if (airspeed_confidence > 0.0) {
        confidence *= airspeed_confidence;
    } else {
        confidence *= 0.7;
    }

    // Factor in sensor count
    int total_sensors = fused_data_.valid_aoa_sensor_count + fused_data_.valid_airspeed_sensor_count;
    if (total_sensors < 3) {
        confidence *= 0.8;  // Penalty for low sensor count
    }

    // Factor in degradation
    if (fused_data_.degraded_mode) {
        confidence *= 0.9;
    }

    return std::max(0.0, std::min(1.0, confidence));
}

void SPSSensorFusionProvider::updatePerformanceMetrics(double update_duration_ms) {
    performance_metrics_["total_updates"]++;

    double total = performance_metrics_["total_updates"];
    double avg = performance_metrics_["avg_update_latency_ms"];

    // Update running average
    performance_metrics_["avg_update_latency_ms"] =
        ((total - 1) * avg + update_duration_ms) / total;

    // Update max
    if (update_duration_ms > performance_metrics_["max_update_latency_ms"]) {
        performance_metrics_["max_update_latency_ms"] = update_duration_ms;
    }

    // Track current confidence
    performance_metrics_["current_confidence"] = fused_data_.overall_confidence;
    performance_metrics_["valid_aoa_sensors"] = fused_data_.valid_aoa_sensor_count;
    performance_metrics_["valid_airspeed_sensors"] = fused_data_.valid_airspeed_sensor_count;
}

void SPSSensorFusionProvider::notifyCallbacks() {
    for (const auto& callback : update_callbacks_) {
        callback(fused_data_);
    }
}

void SPSSensorFusionProvider::addToHistory() {
    if (fusion_history_.size() >= MAX_HISTORY_SIZE) {
        fusion_history_.erase(fusion_history_.begin());
    }
    fusion_history_.push_back(fused_data_);
}

std::vector<SPSSensorChannelData> SPSSensorFusionProvider::getChannelData(
    const std::string& measurement_type) const {

    std::lock_guard<std::mutex> lock(mutex_);

    if (measurement_type == "aoa") {
        return aoa_channels_;
    } else if (measurement_type == "airspeed") {
        return airspeed_channels_;
    } else if (measurement_type == "pitch_rate") {
        return pitch_rate_channels_;
    }

    return {};
}

SPSSensorSelectionDecision SPSSensorFusionProvider::getSelectionDecision(
    const std::string& measurement_type) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = selection_decisions_.find(measurement_type);
    if (it != selection_decisions_.end()) {
        return it->second;
    }

    return SPSSensorSelectionDecision();
}

bool SPSSensorFusionProvider::hasMinimumRedundancy() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return (fused_data_.valid_aoa_sensor_count >= contract_.min_aoa_sensors_required) &&
           (fused_data_.valid_airspeed_sensor_count >= contract_.min_airspeed_sensors_required);
}

bool SPSSensorFusionProvider::hasBackupAvailable() const {
    std::lock_guard<std::mutex> lock(mutex_);

    // Check for computed AoA backup
    for (const auto& channel : aoa_channels_) {
        if (isAoAFallbackSource(channel.source_type) &&
            isUsableAoAChannel(channel)) {
            return true;
        }
    }

    return false;
}

std::string SPSSensorFusionProvider::getOperationalMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return operational_mode_;
}

SensorVotingAlgorithms::VotingResult SPSSensorFusionProvider::getAoAVotingResult() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return aoa_voting_result_;
}

SensorVotingAlgorithms::VotingResult SPSSensorFusionProvider::getAirspeedVotingResult() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return airspeed_voting_result_;
}

StatusCode SPSSensorFusionProvider::forceSensorSource(const std::string& measurement_type,
                                                        SPSSensorSource source,
                                                        const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);

    forced_selections_[measurement_type] = std::make_pair(source, reason);

    std::cout << "SPSSensorFusionProvider: Forced " << measurement_type
              << " to source " << static_cast<int>(source)
              << " for reason: " << reason << std::endl;

    return StatusCode::OK;
}

StatusCode SPSSensorFusionProvider::clearForcedSelections() {
    std::lock_guard<std::mutex> lock(mutex_);

    forced_selections_.clear();

    std::cout << "SPSSensorFusionProvider: Cleared all forced sensor selections" << std::endl;

    return StatusCode::OK;
}

StatusCode SPSSensorFusionProvider::registerUpdateCallback(SPSSensorFusionCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);

    update_callbacks_.push_back(callback);

    return StatusCode::OK;
}

StatusCode SPSSensorFusionProvider::registerViolationCallback(SPSContractViolationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);

    violation_callbacks_.push_back(callback);

    return StatusCode::OK;
}

std::unordered_map<std::string, double> SPSSensorFusionProvider::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return performance_metrics_;
}

std::vector<SPSFusedSensorData> SPSSensorFusionProvider::getFusionHistory(size_t max_entries) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (max_entries >= fusion_history_.size()) {
        return fusion_history_;
    }

    return std::vector<SPSFusedSensorData>(
        fusion_history_.end() - max_entries,
        fusion_history_.end()
    );
}

bool SPSSensorFusionProvider::isReady() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_;
}

KalmanFilter* SPSSensorFusionProvider::getKalmanFilter() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return kalman_filter_;
}

void SPSSensorFusionProvider::setKalmanFilter(KalmanFilter* filter) {
    std::lock_guard<std::mutex> lock(mutex_);
    kalman_filter_ = filter;
}

SPSSensorSource SPSSensorFusionProvider::determineSourceType(const std::string& sensor_id) const {
    if (sensor_id.find("PRIMARY") != std::string::npos) {
        return SPSSensorSource::PRIMARY;
    } else if (sensor_id.find("SECONDARY") != std::string::npos) {
        return SPSSensorSource::SECONDARY;
    } else if (sensor_id.find("TERTIARY") != std::string::npos) {
        return SPSSensorSource::TERTIARY;
    } else if (sensor_id.find("COMPUTED") != std::string::npos) {
        return SPSSensorSource::BACKUP_COMPUTED;
    } else if (sensor_id.find("KALMAN") != std::string::npos) {
        return SPSSensorSource::KALMAN_FILTERED;
    }
    return SPSSensorSource::UNKNOWN;
}

} // namespace ap
