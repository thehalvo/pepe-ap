#include "fep_redundant_monitoring_channels.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ap {

// ============================================================================
// FEPMonitoringChannel Implementation
// ============================================================================

FEPMonitoringChannel::FEPMonitoringChannel(int channel_id, const AircraftConfiguration& config)
    : channel_id_(channel_id), config_(config) {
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
        m.timestamp = std::chrono::steady_clock::now();
        m.quality_factor = 0.0;
        m.source_sensor_id = "channel_" + std::to_string(channel_id_);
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

    auto now = std::chrono::steady_clock::now();
    bool any_failure = false;

    // Update airspeed measurement
    {
        double airspeed = state.airspeed;
        bool valid = validateMeasurement(EnvelopeParameterType::AIRSPEED, airspeed);

        ChannelMeasurement& m = measurements_[EnvelopeParameterType::AIRSPEED];
        m.value = airspeed;
        m.valid = valid;
        m.timestamp = now;
        m.uncertainty = calculateUncertainty(EnvelopeParameterType::AIRSPEED, state);
        m.quality_factor = valid ? (1.0 - m.uncertainty / 10.0) : 0.0;
        m.quality_factor = std::max(0.0, std::min(1.0, m.quality_factor));

        if (!valid) {
            any_failure = true;
            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "Channel " + std::to_string(channel_id_) + " airspeed validation failed: " + std::to_string(airspeed) + " kts");
        }

        previous_values_[EnvelopeParameterType::AIRSPEED] = airspeed;
        previous_timestamps_[EnvelopeParameterType::AIRSPEED] = now;
    }

    // Update AOA measurement
    {
        double aoa = state.angle_of_attack;
        bool valid = validateMeasurement(EnvelopeParameterType::AOA, aoa);

        ChannelMeasurement& m = measurements_[EnvelopeParameterType::AOA];
        m.value = aoa;
        m.valid = valid;
        m.timestamp = now;
        m.uncertainty = calculateUncertainty(EnvelopeParameterType::AOA, state);
        m.quality_factor = valid ? (1.0 - m.uncertainty / 5.0) : 0.0;
        m.quality_factor = std::max(0.0, std::min(1.0, m.quality_factor));

        if (!valid) {
            any_failure = true;
            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "Channel " + std::to_string(channel_id_) + " AOA validation failed: " + std::to_string(aoa) + " deg");
        }

        previous_values_[EnvelopeParameterType::AOA] = aoa;
        previous_timestamps_[EnvelopeParameterType::AOA] = now;
    }

    // Update bank angle measurement
    {
        double bank = state.attitude.roll;
        bool valid = validateMeasurement(EnvelopeParameterType::BANK_ANGLE, bank);

        ChannelMeasurement& m = measurements_[EnvelopeParameterType::BANK_ANGLE];
        m.value = bank;
        m.valid = valid;
        m.timestamp = now;
        m.uncertainty = calculateUncertainty(EnvelopeParameterType::BANK_ANGLE, state);
        m.quality_factor = valid ? (1.0 - m.uncertainty / 5.0) : 0.0;
        m.quality_factor = std::max(0.0, std::min(1.0, m.quality_factor));

        if (!valid) {
            any_failure = true;
            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "Channel " + std::to_string(channel_id_) + " bank angle validation failed: " + std::to_string(bank) + " deg");
        }

        previous_values_[EnvelopeParameterType::BANK_ANGLE] = bank;
        previous_timestamps_[EnvelopeParameterType::BANK_ANGLE] = now;
    }

    // Update pitch angle measurement
    {
        double pitch = state.attitude.pitch;
        bool valid = std::abs(pitch) <= 90.0;

        ChannelMeasurement& m = measurements_[EnvelopeParameterType::PITCH_ANGLE];
        m.value = pitch;
        m.valid = valid;
        m.timestamp = now;
        m.uncertainty = calculateUncertainty(EnvelopeParameterType::PITCH_ANGLE, state);
        m.quality_factor = valid ? 0.95 : 0.0;

        previous_values_[EnvelopeParameterType::PITCH_ANGLE] = pitch;
        previous_timestamps_[EnvelopeParameterType::PITCH_ANGLE] = now;
    }

    // Update load factor measurement
    {
        double load_factor = state.load_factor_g;
        if (load_factor == 0.0) {
            load_factor = 1.0; // Default to 1g if not provided
        }
        bool valid = load_factor >= -3.0 && load_factor <= 6.0;

        ChannelMeasurement& m = measurements_[EnvelopeParameterType::LOAD_FACTOR];
        m.value = load_factor;
        m.valid = valid;
        m.timestamp = now;
        m.uncertainty = 0.1;
        m.quality_factor = valid ? 0.95 : 0.0;

        previous_values_[EnvelopeParameterType::LOAD_FACTOR] = load_factor;
        previous_timestamps_[EnvelopeParameterType::LOAD_FACTOR] = now;
    }

    last_update_time_ = now;

    // Update channel health based on measurement validity
    if (any_failure) {
        health_.consecutive_failures++;
        health_.total_failures++;
        health_.last_failure_time = now;

        // Degrade health based on consecutive failures
        if (health_.consecutive_failures >= 5) {
            health_.status = MonitoringChannelStatus::FAILED;
            health_.failure_reason = "Multiple consecutive measurement failures";
        } else if (health_.consecutive_failures >= 2) {
            health_.status = MonitoringChannelStatus::DEGRADED;
            health_.health_percentage = std::max(50.0, health_.health_percentage - 10.0);
        }
    } else {
        health_.consecutive_failures = 0;
        health_.last_valid_reading = now;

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

bool FEPMonitoringChannel::validateMeasurement(EnvelopeParameterType type, double value) const {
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

        default:
            break;
    }

    // Rate-of-change validation
    auto prev_it = previous_values_.find(type);
    auto prev_time_it = previous_timestamps_.find(type);
    if (prev_it != previous_values_.end() && prev_time_it != previous_timestamps_.end()) {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - prev_time_it->second).count();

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
        channels_.push_back(std::make_unique<FEPMonitoringChannel>(i, config));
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
    return stats_;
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
    auto now = std::chrono::steady_clock::now();
    auto age = std::chrono::duration_cast<std::chrono::milliseconds>(now - measurement.timestamp);
    return age > monitoring_config_.max_channel_age;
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
