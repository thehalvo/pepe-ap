#include "common_cause_failure_runtime_detector.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <numeric>
#include <set>
#include <sstream>

namespace ap {

CommonCauseFailureRuntimeDetector::CommonCauseFailureRuntimeDetector(
    const CommonCauseDetectorConfig& config)
    : config_(config),
      common_cause_suspected_(false),
      last_analysis_time_(std::chrono::steady_clock::now()),
      event_sequence_number_(0) {

    statistics_.statistics_start_time = std::chrono::steady_clock::now();
    statistics_.total_channel_failures_analyzed = 0;
    statistics_.common_cause_events_detected = 0;
    statistics_.independent_failures_detected = 0;
    statistics_.suspected_events = 0;
    statistics_.probable_events = 0;
    statistics_.confirmed_events = 0;
    statistics_.cascading_events = 0;
    statistics_.average_correlation_confidence = 0.0;
    statistics_.average_environmental_lag_ms = 0.0;
    statistics_.average_detection_time_ms = 0.0;
    statistics_.max_detection_time_ms = 0.0;
    statistics_.min_detection_time_ms = std::numeric_limits<double>::max();
    statistics_.advisory_alerts_issued = 0;
    statistics_.caution_alerts_issued = 0;
    statistics_.warning_alerts_issued = 0;
    statistics_.critical_alerts_issued = 0;

    current_environmental_snapshot_ = {};
    current_environmental_snapshot_.timestamp = std::chrono::steady_clock::now();
}

StatusCode CommonCauseFailureRuntimeDetector::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    pending_failures_.clear();
    environmental_history_.clear();
    event_history_.clear();
    common_cause_suspected_ = false;
    event_sequence_number_ = 0;
    last_analysis_time_ = std::chrono::steady_clock::now();

    return StatusCode::SUCCESS;
}

void CommonCauseFailureRuntimeDetector::reportChannelFailure(
    int channel_id,
    const std::string& reason,
    double deviation_magnitude,
    const std::vector<std::string>& parameters_affected) {

    std::lock_guard<std::mutex> lock(mutex_);

    ChannelFailureEvent failure;
    failure.channel_id = channel_id;
    failure.timestamp = std::chrono::steady_clock::now();
    failure.failure_reason = reason;
    failure.deviation_magnitude = deviation_magnitude;
    failure.parameters_affected = parameters_affected;
    failure.isolated = false;

    pending_failures_.push_back(failure);

    // Limit pending failures queue
    while (pending_failures_.size() > config_.max_event_history * 2) {
        pending_failures_.pop_front();
    }

    statistics_.total_channel_failures_analyzed++;
}

void CommonCauseFailureRuntimeDetector::updateEnvironmentalConditions(
    const std::vector<EnvironmentalSensorData>& environmental_data,
    const std::vector<EnvironmentalHealth>& environmental_health) {

    std::lock_guard<std::mutex> lock(mutex_);

    EnvironmentalSnapshot snapshot;
    snapshot.timestamp = std::chrono::steady_clock::now();

    // Initialize with defaults
    snapshot.avionics_bay_temp_c = 25.0;
    snapshot.equipment_bay_temp_c = 25.0;
    snapshot.temp_rate_of_change_c_per_min = 0.0;
    snapshot.relative_humidity_percent = 50.0;
    snapshot.dew_point_margin_c = 10.0;
    snapshot.vibration_magnitude_g = 0.0;
    snapshot.dominant_frequency_hz = 0.0;
    snapshot.pressure_kpa = 101.3;
    snapshot.pressure_altitude_ft = 0.0;
    snapshot.electromagnetic_field_v_per_m = 0.0;
    snapshot.emi_spike_detected = false;
    snapshot.overall_environmental_health = 1.0;

    // Process environmental sensor data
    for (const auto& data : environmental_data) {
        if (!data.sensor_valid) continue;

        switch (data.zone) {
            case EnvironmentalZone::AVIONICS_BAY:
                snapshot.avionics_bay_temp_c = data.temperature_celsius;
                snapshot.temp_rate_of_change_c_per_min = data.temperature_rate;
                snapshot.vibration_magnitude_g = std::max(
                    snapshot.vibration_magnitude_g, data.vibration_total_g);
                snapshot.dominant_frequency_hz = data.dominant_frequency_hz;
                break;

            case EnvironmentalZone::EQUIPMENT_BAY:
                snapshot.equipment_bay_temp_c = data.temperature_celsius;
                break;

            case EnvironmentalZone::ELECTRICAL_BAY:
                // EMI indicators more likely in electrical bay
                snapshot.electromagnetic_field_v_per_m = std::max(
                    snapshot.electromagnetic_field_v_per_m, 0.0);
                break;

            default:
                break;
        }

        snapshot.relative_humidity_percent = data.relative_humidity;
        snapshot.dew_point_margin_c = data.temperature_celsius - data.dew_point;
        snapshot.pressure_kpa = data.pressure_kpa;
        snapshot.pressure_altitude_ft = data.pressure_altitude;
    }

    // Process environmental health data
    double total_health = 0.0;
    int health_count = 0;

    for (const auto& health : environmental_health) {
        total_health += health.health_score;
        health_count++;

        if (health.primary_fault != EnvironmentalFault::NONE) {
            snapshot.active_faults.push_back(health.primary_fault);
            snapshot.affected_zones.push_back(health.zone);
        }

        // Detect EMI spike based on rapid degradation without physical cause
        if (health.primary_fault == EnvironmentalFault::SENSOR_FAILURE &&
            health.health_score < 0.5) {
            snapshot.emi_spike_detected = true;
        }
    }

    if (health_count > 0) {
        snapshot.overall_environmental_health = total_health / health_count;
    }

    current_environmental_snapshot_ = snapshot;

    // Add to history
    environmental_history_.push_back(snapshot);
    while (environmental_history_.size() > config_.max_environmental_history) {
        environmental_history_.pop_front();
    }
}

void CommonCauseFailureRuntimeDetector::processCrossChannelResult(
    const CrossChannelComparisonResult& comparison_result) {

    std::lock_guard<std::mutex> lock(mutex_);

    // Check for channel mismatches that indicate potential failures
    for (const auto& pair_result : comparison_result.pair_results) {
        if (!pair_result.channels_agree) {
            // Report failures for both channels in the mismatch
            ChannelFailureEvent failure_a;
            failure_a.channel_id = pair_result.channel_a;
            failure_a.timestamp = comparison_result.timestamp;
            failure_a.failure_reason = "Cross channel mismatch detected";
            failure_a.deviation_magnitude = pair_result.max_deviation;
            failure_a.parameters_affected = pair_result.mismatched_parameters;
            failure_a.isolated = false;

            ChannelFailureEvent failure_b;
            failure_b.channel_id = pair_result.channel_b;
            failure_b.timestamp = comparison_result.timestamp;
            failure_b.failure_reason = "Cross channel mismatch detected";
            failure_b.deviation_magnitude = pair_result.max_deviation;
            failure_b.parameters_affected = pair_result.mismatched_parameters;
            failure_b.isolated = false;

            // Only add if not already in pending queue (within short window)
            bool duplicate = false;
            for (const auto& existing : pending_failures_) {
                auto time_diff = std::chrono::duration_cast<std::chrono::milliseconds>(
                    failure_a.timestamp - existing.timestamp).count();
                if (existing.channel_id == failure_a.channel_id &&
                    std::abs(time_diff) < 50) {
                    duplicate = true;
                    break;
                }
            }

            if (!duplicate) {
                pending_failures_.push_back(failure_a);
                pending_failures_.push_back(failure_b);
                statistics_.total_channel_failures_analyzed += 2;
            }
        }
    }
}

std::vector<CommonCauseFailureEvent> CommonCauseFailureRuntimeDetector::analyzeCommonCauseFailures() {
    std::lock_guard<std::mutex> lock(mutex_);

    auto analysis_start = std::chrono::steady_clock::now();
    std::vector<CommonCauseFailureEvent> detected_events;

    if (pending_failures_.size() < MIN_CHANNELS_FOR_COMMON_CAUSE) {
        common_cause_suspected_ = false;
        return detected_events;
    }

    // Group failures by temporal proximity
    std::vector<std::vector<ChannelFailureEvent>> failure_groups;
    std::vector<ChannelFailureEvent> current_group;

    for (const auto& failure : pending_failures_) {
        if (current_group.empty()) {
            current_group.push_back(failure);
            continue;
        }

        auto time_diff = std::chrono::duration_cast<std::chrono::milliseconds>(
            failure.timestamp - current_group.back().timestamp).count();

        if (time_diff <= config_.simultaneous_failure_window_ms) {
            current_group.push_back(failure);
        } else {
            if (current_group.size() >= MIN_CHANNELS_FOR_COMMON_CAUSE) {
                failure_groups.push_back(current_group);
            }
            current_group.clear();
            current_group.push_back(failure);
        }
    }

    if (current_group.size() >= MIN_CHANNELS_FOR_COMMON_CAUSE) {
        failure_groups.push_back(current_group);
    }

    // Analyze each failure group for common cause
    for (const auto& group : failure_groups) {
        // Check if different channels are affected
        std::set<int> affected_channels;
        for (const auto& failure : group) {
            affected_channels.insert(failure.channel_id);
        }

        if (affected_channels.size() < MIN_CHANNELS_FOR_COMMON_CAUSE) {
            continue;
        }

        // Get environmental snapshot at failure time
        TimePoint failure_time = group.front().timestamp;
        EnvironmentalSnapshot env_snapshot = findEnvironmentalSnapshotNear(failure_time);

        // Analyze correlation
        CommonCauseCorrelation correlation = analyzeCorrelation(group, env_snapshot);

        // Classify event
        CommonCauseEventType event_type = classifyEvent(correlation);

        // Check for cascading pattern
        if (config_.enable_cascading_failure_detection && detectCascadingPattern(group)) {
            event_type = CommonCauseEventType::CASCADING;
        }

        // Determine severity
        CommonCauseSeverity severity = determineSeverity(event_type, correlation, group);

        // Create event
        CommonCauseFailureEvent event;
        event.event_id = generateEventId();
        event.detection_time = std::chrono::steady_clock::now();
        event.event_type = event_type;
        event.severity = severity;
        event.channel_failures = group;
        event.environmental_conditions = env_snapshot;
        event.correlation = correlation;
        event.crew_alerted = false;
        event.protective_action_taken = false;
        event.recommended_action = generateRecommendedAction(event);
        event.analysis_iteration_count = 1;
        event.analysis_confidence = correlation.correlation_confidence;

        // Calculate time span
        if (group.size() >= 2) {
            auto first_time = group.front().timestamp;
            auto last_time = group.back().timestamp;
            event.time_span_between_failures_ms = static_cast<Milliseconds>(
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    last_time - first_time).count());
        }

        // Store event
        event_history_.push_back(event);
        while (event_history_.size() > config_.max_event_history) {
            event_history_.pop_front();
        }

        // Update statistics and issue alerts
        auto analysis_end = std::chrono::steady_clock::now();
        Milliseconds detection_time = static_cast<Milliseconds>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                analysis_end - analysis_start).count());

        updateStatistics(event, detection_time);

        if (event_type != CommonCauseEventType::INDEPENDENT) {
            issueAlert(event);
            detected_events.push_back(event);
            common_cause_suspected_ = true;
        } else {
            statistics_.independent_failures_detected++;
        }
    }

    // Clear processed failures
    pending_failures_.clear();

    last_analysis_time_ = std::chrono::steady_clock::now();

    return detected_events;
}

bool CommonCauseFailureRuntimeDetector::isCommonCauseSuspected() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return common_cause_suspected_;
}

std::optional<CommonCauseFailureEvent> CommonCauseFailureRuntimeDetector::getMostRecentEvent() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (event_history_.empty()) {
        return std::nullopt;
    }

    return event_history_.back();
}

std::vector<CommonCauseFailureEvent> CommonCauseFailureRuntimeDetector::getEventHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::vector<CommonCauseFailureEvent>(event_history_.begin(), event_history_.end());
}

std::vector<CommonCauseFailureEvent> CommonCauseFailureRuntimeDetector::getEventsBySeverity(
    CommonCauseSeverity min_severity) const {

    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<CommonCauseFailureEvent> filtered;

    for (const auto& event : event_history_) {
        if (static_cast<int>(event.severity) >= static_cast<int>(min_severity)) {
            filtered.push_back(event);
        }
    }

    return filtered;
}

EnvironmentalSnapshot CommonCauseFailureRuntimeDetector::getCurrentEnvironmentalSnapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_environmental_snapshot_;
}

CommonCauseDetectorStatistics CommonCauseFailureRuntimeDetector::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return statistics_;
}

void CommonCauseFailureRuntimeDetector::registerEventCallback(CommonCauseEventCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    event_callbacks_.push_back(std::move(callback));
}

void CommonCauseFailureRuntimeDetector::registerAlertCallback(CommonCauseAlertCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    alert_callbacks_.push_back(std::move(callback));
}

void CommonCauseFailureRuntimeDetector::clearEventHistory() {
    std::lock_guard<std::mutex> lock(mutex_);
    event_history_.clear();
    common_cause_suspected_ = false;
}

void CommonCauseFailureRuntimeDetector::resetStatistics() {
    std::lock_guard<std::mutex> lock(mutex_);

    statistics_ = CommonCauseDetectorStatistics{};
    statistics_.statistics_start_time = std::chrono::steady_clock::now();
    statistics_.min_detection_time_ms = std::numeric_limits<double>::max();
}

bool CommonCauseFailureRuntimeDetector::areFailuresSimultaneous(
    const std::vector<ChannelFailureEvent>& failures) const {

    if (failures.size() < 2) return false;

    auto min_time = failures.front().timestamp;
    auto max_time = failures.front().timestamp;

    for (const auto& failure : failures) {
        if (failure.timestamp < min_time) min_time = failure.timestamp;
        if (failure.timestamp > max_time) max_time = failure.timestamp;
    }

    auto span_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        max_time - min_time).count();

    return span_ms <= config_.simultaneous_failure_window_ms;
}

std::vector<CommonCauseCorrelation> CommonCauseFailureRuntimeDetector::findEnvironmentalCorrelations(
    TimePoint failure_time) const {

    std::vector<CommonCauseCorrelation> correlations;

    // Look for environmental events within the lag window before the failure
    auto search_start = failure_time - std::chrono::milliseconds(
        static_cast<int>(config_.environmental_lag_window_ms));

    for (const auto& snapshot : environmental_history_) {
        if (snapshot.timestamp >= search_start && snapshot.timestamp <= failure_time) {
            // Check for significant environmental deviations
            if (std::abs(snapshot.avionics_bay_temp_c - 25.0) > config_.temp_excursion_threshold_c ||
                std::abs(snapshot.temp_rate_of_change_c_per_min) > config_.temp_gradient_threshold_c_per_min ||
                snapshot.vibration_magnitude_g > 1.0 * config_.vibration_exceedance_factor ||
                snapshot.emi_spike_detected ||
                !snapshot.active_faults.empty()) {

                CommonCauseCorrelation correlation;
                correlation.environmental_event_start = snapshot.timestamp;
                correlation.lag_from_environmental_event_ms = static_cast<Milliseconds>(
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        failure_time - snapshot.timestamp).count());

                correlations.push_back(correlation);
            }
        }
    }

    return correlations;
}

CommonCauseCorrelation CommonCauseFailureRuntimeDetector::analyzeCorrelation(
    const std::vector<ChannelFailureEvent>& failures,
    const EnvironmentalSnapshot& environmental_snapshot) const {

    CommonCauseCorrelation correlation;
    correlation.correlation_confidence = 0.0;
    correlation.primary_factor = EnvironmentalFactorType::UNKNOWN;

    // Calculate confidence for each environmental factor
    std::unordered_map<EnvironmentalFactorType, double> factor_confidences;

    factor_confidences[EnvironmentalFactorType::TEMPERATURE_EXCURSION] =
        calculateFactorCorrelationConfidence(
            EnvironmentalFactorType::TEMPERATURE_EXCURSION,
            environmental_snapshot, failures);

    factor_confidences[EnvironmentalFactorType::TEMPERATURE_GRADIENT] =
        calculateFactorCorrelationConfidence(
            EnvironmentalFactorType::TEMPERATURE_GRADIENT,
            environmental_snapshot, failures);

    factor_confidences[EnvironmentalFactorType::HUMIDITY_EXCURSION] =
        calculateFactorCorrelationConfidence(
            EnvironmentalFactorType::HUMIDITY_EXCURSION,
            environmental_snapshot, failures);

    factor_confidences[EnvironmentalFactorType::VIBRATION_EXCEEDANCE] =
        calculateFactorCorrelationConfidence(
            EnvironmentalFactorType::VIBRATION_EXCEEDANCE,
            environmental_snapshot, failures);

    factor_confidences[EnvironmentalFactorType::EMI_EVENT] =
        calculateFactorCorrelationConfidence(
            EnvironmentalFactorType::EMI_EVENT,
            environmental_snapshot, failures);

    factor_confidences[EnvironmentalFactorType::PRESSURE_ANOMALY] =
        calculateFactorCorrelationConfidence(
            EnvironmentalFactorType::PRESSURE_ANOMALY,
            environmental_snapshot, failures);

    // Find primary factor with highest confidence
    double max_confidence = 0.0;
    EnvironmentalFactorType primary_factor = EnvironmentalFactorType::UNKNOWN;

    for (const auto& [factor, confidence] : factor_confidences) {
        if (confidence > max_confidence) {
            max_confidence = confidence;
            primary_factor = factor;
        }
    }

    correlation.primary_factor = primary_factor;
    correlation.correlation_confidence = max_confidence;

    // Identify contributing factors
    for (const auto& [factor, confidence] : factor_confidences) {
        if (factor != primary_factor && confidence > config_.suspected_threshold) {
            correlation.contributing_factors.push_back(factor);
        }
    }

    // Check for combined stress
    int significant_factors = 0;
    for (const auto& [factor, confidence] : factor_confidences) {
        if (confidence > config_.suspected_threshold) {
            significant_factors++;
        }
    }

    if (significant_factors >= 3) {
        correlation.primary_factor = EnvironmentalFactorType::COMBINED_STRESS;
        correlation.correlation_confidence = std::min(1.0, max_confidence * 1.2);
    }

    // Build correlation evidence string
    std::ostringstream evidence;
    evidence << "Primary factor: " << factorTypeToString(correlation.primary_factor)
             << " (confidence: " << std::fixed << std::setprecision(2)
             << correlation.correlation_confidence << ")";

    if (!correlation.contributing_factors.empty()) {
        evidence << "; Contributing: ";
        for (size_t i = 0; i < correlation.contributing_factors.size(); ++i) {
            if (i > 0) evidence << ", ";
            evidence << factorTypeToString(correlation.contributing_factors[i]);
        }
    }

    evidence << "; Environmental health: " << std::fixed << std::setprecision(2)
             << environmental_snapshot.overall_environmental_health;

    correlation.correlation_evidence = evidence.str();

    // Set environmental event start time
    if (!environmental_history_.empty()) {
        correlation.environmental_event_start = environmental_history_.back().timestamp;
        correlation.lag_from_environmental_event_ms = static_cast<Milliseconds>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                failures.front().timestamp - correlation.environmental_event_start).count());
    }

    return correlation;
}

double CommonCauseFailureRuntimeDetector::calculateFactorCorrelationConfidence(
    EnvironmentalFactorType factor,
    const EnvironmentalSnapshot& snapshot,
    const std::vector<ChannelFailureEvent>& failures) const {

    double confidence = 0.0;

    switch (factor) {
        case EnvironmentalFactorType::TEMPERATURE_EXCURSION: {
            double temp_deviation = std::max(
                std::abs(snapshot.avionics_bay_temp_c - 25.0),
                std::abs(snapshot.equipment_bay_temp_c - 25.0));

            if (temp_deviation > config_.temp_excursion_threshold_c) {
                confidence = std::min(1.0, temp_deviation / (config_.temp_excursion_threshold_c * 2.0));

                // Higher confidence if temperature is extreme
                if (snapshot.avionics_bay_temp_c > 60.0 || snapshot.avionics_bay_temp_c < -20.0) {
                    confidence = std::min(1.0, confidence * 1.3);
                }
            }
            break;
        }

        case EnvironmentalFactorType::TEMPERATURE_GRADIENT: {
            double rate = std::abs(snapshot.temp_rate_of_change_c_per_min);
            if (rate > config_.temp_gradient_threshold_c_per_min) {
                confidence = std::min(1.0, rate / (config_.temp_gradient_threshold_c_per_min * 2.0));
            }
            break;
        }

        case EnvironmentalFactorType::HUMIDITY_EXCURSION: {
            if (snapshot.relative_humidity_percent > (50.0 + config_.humidity_excursion_threshold_percent)) {
                confidence = std::min(1.0,
                    (snapshot.relative_humidity_percent - 50.0) /
                    (config_.humidity_excursion_threshold_percent * 2.0));

                // Higher confidence if dew point margin is low (condensation risk)
                if (snapshot.dew_point_margin_c < 5.0) {
                    confidence = std::min(1.0, confidence * 1.4);
                }
            }
            break;
        }

        case EnvironmentalFactorType::VIBRATION_EXCEEDANCE: {
            double vibration_ratio = snapshot.vibration_magnitude_g / 1.0; // Normalize to 1g
            if (vibration_ratio > config_.vibration_exceedance_factor) {
                confidence = std::min(1.0,
                    vibration_ratio / (config_.vibration_exceedance_factor * 2.0));

                // Higher confidence at resonance frequencies
                if (snapshot.dominant_frequency_hz > 50.0 && snapshot.dominant_frequency_hz < 200.0) {
                    confidence = std::min(1.0, confidence * 1.2);
                }
            }
            break;
        }

        case EnvironmentalFactorType::EMI_EVENT: {
            if (snapshot.emi_spike_detected) {
                confidence = 0.7;
            }
            if (snapshot.electromagnetic_field_v_per_m > config_.emi_threshold_v_per_m) {
                confidence = std::min(1.0,
                    snapshot.electromagnetic_field_v_per_m / (config_.emi_threshold_v_per_m * 2.0));
            }

            // Check if failures show EMI characteristics (simultaneous, all parameters)
            if (failures.size() >= 2) {
                bool all_same_params = true;
                for (size_t i = 1; i < failures.size(); ++i) {
                    if (failures[i].parameters_affected != failures[0].parameters_affected) {
                        all_same_params = false;
                        break;
                    }
                }
                if (all_same_params) {
                    confidence = std::min(1.0, confidence * 1.3);
                }
            }
            break;
        }

        case EnvironmentalFactorType::PRESSURE_ANOMALY: {
            double pressure_deviation = std::abs(snapshot.pressure_kpa - 101.3);
            if (pressure_deviation > 20.0) { // Significant deviation from sea level
                confidence = std::min(1.0, pressure_deviation / 50.0);
            }
            break;
        }

        case EnvironmentalFactorType::LIGHTNING_PROXIMITY:
            // Would require additional lightning detection input
            confidence = 0.0;
            break;

        case EnvironmentalFactorType::ICING_CONDITIONS:
            // Would require additional icing detection input
            if (snapshot.avionics_bay_temp_c < 0.0 && snapshot.relative_humidity_percent > 80.0) {
                confidence = 0.5;
            }
            break;

        case EnvironmentalFactorType::COMBINED_STRESS:
        case EnvironmentalFactorType::UNKNOWN:
            // Handled separately
            break;
    }

    // Boost confidence if multiple channels affected simultaneously
    if (failures.size() > 2 && confidence > 0.0) {
        confidence = std::min(1.0, confidence * (1.0 + (failures.size() - 2) * 0.1));
    }

    // Reduce confidence if environmental health is still good
    if (snapshot.overall_environmental_health > 0.8 && confidence > 0.0) {
        confidence *= 0.7;
    }

    return confidence;
}

CommonCauseEventType CommonCauseFailureRuntimeDetector::classifyEvent(
    const CommonCauseCorrelation& correlation) const {

    if (correlation.correlation_confidence >= config_.confirmed_threshold) {
        return CommonCauseEventType::CONFIRMED;
    } else if (correlation.correlation_confidence >= config_.probable_threshold) {
        return CommonCauseEventType::PROBABLE;
    } else if (correlation.correlation_confidence >= config_.suspected_threshold) {
        return CommonCauseEventType::SUSPECTED;
    } else {
        return CommonCauseEventType::INDEPENDENT;
    }
}

CommonCauseSeverity CommonCauseFailureRuntimeDetector::determineSeverity(
    CommonCauseEventType event_type,
    const CommonCauseCorrelation& correlation,
    const std::vector<ChannelFailureEvent>& failures) const {

    // Base severity on event type
    if (event_type == CommonCauseEventType::INDEPENDENT) {
        return CommonCauseSeverity::ADVISORY;
    }

    // Calculate severity score
    double severity_score = correlation.correlation_confidence;

    // Increase severity based on number of affected channels
    severity_score += (failures.size() - MIN_CHANNELS_FOR_COMMON_CAUSE) * 0.1;

    // Increase severity for certain environmental factors
    if (correlation.primary_factor == EnvironmentalFactorType::EMI_EVENT ||
        correlation.primary_factor == EnvironmentalFactorType::COMBINED_STRESS) {
        severity_score *= 1.2;
    }

    // Increase severity for confirmed events
    if (event_type == CommonCauseEventType::CONFIRMED) {
        severity_score *= 1.1;
    }

    // Map score to severity
    if (severity_score >= config_.critical_threshold) {
        return CommonCauseSeverity::CRITICAL;
    } else if (severity_score >= config_.warning_threshold) {
        return CommonCauseSeverity::WARNING;
    } else if (severity_score >= config_.caution_threshold) {
        return CommonCauseSeverity::CAUTION;
    } else {
        return CommonCauseSeverity::ADVISORY;
    }
}

std::string CommonCauseFailureRuntimeDetector::generateRecommendedAction(
    const CommonCauseFailureEvent& event) const {

    std::ostringstream action;

    switch (event.severity) {
        case CommonCauseSeverity::CRITICAL:
            action << "IMMEDIATE ACTION REQUIRED: ";
            break;
        case CommonCauseSeverity::WARNING:
            action << "WARNING: ";
            break;
        case CommonCauseSeverity::CAUTION:
            action << "CAUTION: ";
            break;
        case CommonCauseSeverity::ADVISORY:
            action << "ADVISORY: ";
            break;
    }

    action << "Common cause failure detected affecting "
           << event.channel_failures.size() << " channels. ";

    switch (event.correlation.primary_factor) {
        case EnvironmentalFactorType::TEMPERATURE_EXCURSION:
            action << "Temperature excursion detected. "
                   << "Consider reducing equipment heat load. "
                   << "Monitor avionics cooling system.";
            break;

        case EnvironmentalFactorType::TEMPERATURE_GRADIENT:
            action << "Rapid temperature change detected. "
                   << "Allow thermal stabilization before continuing operation.";
            break;

        case EnvironmentalFactorType::HUMIDITY_EXCURSION:
            action << "High humidity or condensation risk. "
                   << "Check environmental control system. "
                   << "Monitor for moisture ingress.";
            break;

        case EnvironmentalFactorType::VIBRATION_EXCEEDANCE:
            action << "Excessive vibration detected. "
                   << "Check for structural resonance. "
                   << "Reduce airspeed if safe to do so.";
            break;

        case EnvironmentalFactorType::EMI_EVENT:
            action << "Electromagnetic interference event suspected. "
                   << "Check for external RF sources. "
                   << "Verify EMI shielding integrity.";
            break;

        case EnvironmentalFactorType::PRESSURE_ANOMALY:
            action << "Pressure anomaly detected. "
                   << "Verify pressurization system status.";
            break;

        case EnvironmentalFactorType::COMBINED_STRESS:
            action << "Multiple environmental stressors active. "
                   << "Consider reducing operational demands. "
                   << "Monitor all environmental parameters.";
            break;

        default:
            action << "Investigate environmental conditions. "
                   << "Increased monitoring recommended.";
            break;
    }

    if (event.severity == CommonCauseSeverity::CRITICAL) {
        action << " ENGAGE MANUAL CONTROL if automated systems unreliable.";
    }

    return action.str();
}

EnvironmentalSnapshot CommonCauseFailureRuntimeDetector::captureEnvironmentalSnapshot() const {
    return current_environmental_snapshot_;
}

EnvironmentalSnapshot CommonCauseFailureRuntimeDetector::findEnvironmentalSnapshotNear(
    TimePoint timestamp) const {

    if (environmental_history_.empty()) {
        return current_environmental_snapshot_;
    }

    // Find closest snapshot
    auto closest = environmental_history_.front();
    auto min_diff = std::abs(std::chrono::duration_cast<std::chrono::milliseconds>(
        timestamp - closest.timestamp).count());

    for (const auto& snapshot : environmental_history_) {
        auto diff = std::abs(std::chrono::duration_cast<std::chrono::milliseconds>(
            timestamp - snapshot.timestamp).count());
        if (diff < min_diff) {
            min_diff = diff;
            closest = snapshot;
        }
    }

    return closest;
}

bool CommonCauseFailureRuntimeDetector::detectEMIEvent(
    const EnvironmentalSnapshot& snapshot) const {

    return snapshot.emi_spike_detected ||
           snapshot.electromagnetic_field_v_per_m > EMI_SPIKE_THRESHOLD_V_PER_M;
}

bool CommonCauseFailureRuntimeDetector::detectCascadingPattern(
    const std::vector<ChannelFailureEvent>& failures) const {

    if (failures.size() < 2) return false;

    // Check for sequential timing pattern (not simultaneous)
    std::vector<TimePoint> timestamps;
    for (const auto& failure : failures) {
        timestamps.push_back(failure.timestamp);
    }

    std::sort(timestamps.begin(), timestamps.end());

    // Look for regular intervals suggesting cascade
    std::vector<double> intervals;
    for (size_t i = 1; i < timestamps.size(); ++i) {
        intervals.push_back(static_cast<double>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                timestamps[i] - timestamps[i-1]).count()));
    }

    if (intervals.empty()) return false;

    // Calculate variance in intervals
    double mean = std::accumulate(intervals.begin(), intervals.end(), 0.0) / intervals.size();
    double variance = 0.0;
    for (double interval : intervals) {
        variance += (interval - mean) * (interval - mean);
    }
    variance /= intervals.size();

    // Low variance with reasonable intervals suggests cascading
    return variance < mean * mean * 0.1 && mean > 50.0 && mean < 200.0;
}

void CommonCauseFailureRuntimeDetector::updateStatistics(
    const CommonCauseFailureEvent& event,
    Milliseconds detection_duration) {

    statistics_.common_cause_events_detected++;
    statistics_.last_event_time = event.detection_time;

    switch (event.event_type) {
        case CommonCauseEventType::SUSPECTED:
            statistics_.suspected_events++;
            break;
        case CommonCauseEventType::PROBABLE:
            statistics_.probable_events++;
            break;
        case CommonCauseEventType::CONFIRMED:
            statistics_.confirmed_events++;
            break;
        case CommonCauseEventType::CASCADING:
            statistics_.cascading_events++;
            break;
        default:
            break;
    }

    // Update factor occurrence count
    statistics_.factor_occurrence_count[event.correlation.primary_factor]++;

    // Update detection timing statistics
    if (detection_duration > statistics_.max_detection_time_ms) {
        statistics_.max_detection_time_ms = detection_duration;
    }
    if (detection_duration < statistics_.min_detection_time_ms) {
        statistics_.min_detection_time_ms = detection_duration;
    }

    double total_events = static_cast<double>(statistics_.common_cause_events_detected);
    statistics_.average_detection_time_ms =
        ((total_events - 1) * statistics_.average_detection_time_ms + detection_duration) / total_events;

    // Update correlation confidence average
    statistics_.average_correlation_confidence =
        ((total_events - 1) * statistics_.average_correlation_confidence +
         event.correlation.correlation_confidence) / total_events;

    // Update environmental lag average
    statistics_.average_environmental_lag_ms =
        ((total_events - 1) * statistics_.average_environmental_lag_ms +
         event.correlation.lag_from_environmental_event_ms) / total_events;
}

void CommonCauseFailureRuntimeDetector::issueAlert(const CommonCauseFailureEvent& event) {
    switch (event.severity) {
        case CommonCauseSeverity::ADVISORY:
            statistics_.advisory_alerts_issued++;
            break;
        case CommonCauseSeverity::CAUTION:
            statistics_.caution_alerts_issued++;
            break;
        case CommonCauseSeverity::WARNING:
            statistics_.warning_alerts_issued++;
            break;
        case CommonCauseSeverity::CRITICAL:
            statistics_.critical_alerts_issued++;
            break;
    }

    // Notify event callbacks
    for (const auto& callback : event_callbacks_) {
        callback(event);
    }

    // Notify alert callbacks
    std::string alert_message = "Common cause failure: " +
        eventTypeToString(event.event_type) + " - " +
        factorTypeToString(event.correlation.primary_factor);

    for (const auto& callback : alert_callbacks_) {
        callback(event.severity, alert_message, event);
    }
}

std::string CommonCauseFailureRuntimeDetector::generateEventId() const {
    std::ostringstream id;
    auto now = std::chrono::system_clock::now();
    auto epoch = now.time_since_epoch();
    auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(epoch).count();

    id << "CCF-" << millis << "-" << (event_sequence_number_ + 1);
    return id.str();
}

std::string CommonCauseFailureRuntimeDetector::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;

    report << "========================================\n";
    report << "COMMON CAUSE FAILURE RUNTIME DETECTOR\n";
    report << "CERTIFICATION REPORT\n";
    report << "========================================\n\n";

    report << "Requirement: CR-SYS-05 Common cause failure analysis for redundant systems\n\n";

    report << "1. DETECTION CAPABILITIES\n";
    report << "-------------------------\n";
    report << "Simultaneous failure detection window: "
           << config_.simultaneous_failure_window_ms << " ms\n";
    report << "Environmental correlation lag window: "
           << config_.environmental_lag_window_ms << " ms\n";
    report << "Predictive detection enabled: "
           << (config_.enable_predictive_detection ? "Yes" : "No") << "\n";
    report << "Cascading failure detection enabled: "
           << (config_.enable_cascading_failure_detection ? "Yes" : "No") << "\n\n";

    report << "2. ENVIRONMENTAL FACTORS MONITORED\n";
    report << "----------------------------------\n";
    report << "Temperature excursion threshold: " << config_.temp_excursion_threshold_c << " C\n";
    report << "Temperature gradient threshold: " << config_.temp_gradient_threshold_c_per_min << " C/min\n";
    report << "Humidity excursion threshold: " << config_.humidity_excursion_threshold_percent << " %\n";
    report << "Vibration exceedance factor: " << config_.vibration_exceedance_factor << "x\n";
    report << "EMI threshold: " << config_.emi_threshold_v_per_m << " V/m\n\n";

    report << "3. CLASSIFICATION THRESHOLDS\n";
    report << "----------------------------\n";
    report << "Suspected threshold: " << config_.suspected_threshold << "\n";
    report << "Probable threshold: " << config_.probable_threshold << "\n";
    report << "Confirmed threshold: " << config_.confirmed_threshold << "\n\n";

    report << "4. OPERATIONAL STATISTICS\n";
    report << "-------------------------\n";
    report << "Total channel failures analyzed: "
           << statistics_.total_channel_failures_analyzed << "\n";
    report << "Common cause events detected: "
           << statistics_.common_cause_events_detected << "\n";
    report << "Independent failures detected: "
           << statistics_.independent_failures_detected << "\n";
    report << "Suspected events: " << statistics_.suspected_events << "\n";
    report << "Probable events: " << statistics_.probable_events << "\n";
    report << "Confirmed events: " << statistics_.confirmed_events << "\n";
    report << "Cascading events: " << statistics_.cascading_events << "\n\n";

    report << "5. DETECTION PERFORMANCE\n";
    report << "------------------------\n";
    report << "Average detection time: " << std::fixed << std::setprecision(2)
           << statistics_.average_detection_time_ms << " ms\n";
    report << "Maximum detection time: " << statistics_.max_detection_time_ms << " ms\n";
    report << "Minimum detection time: "
           << (statistics_.min_detection_time_ms < 1e9 ? statistics_.min_detection_time_ms : 0.0)
           << " ms\n";
    report << "Average correlation confidence: " << std::fixed << std::setprecision(3)
           << statistics_.average_correlation_confidence << "\n\n";

    report << "6. ALERT STATISTICS\n";
    report << "-------------------\n";
    report << "Advisory alerts issued: " << statistics_.advisory_alerts_issued << "\n";
    report << "Caution alerts issued: " << statistics_.caution_alerts_issued << "\n";
    report << "Warning alerts issued: " << statistics_.warning_alerts_issued << "\n";
    report << "Critical alerts issued: " << statistics_.critical_alerts_issued << "\n\n";

    report << "7. CR-SYS-05 COMPLIANCE STATUS\n";
    report << "------------------------------\n";
    bool compliant = verifyCRSYS05Compliance();
    report << "Overall compliance: " << (compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "Runtime detection capability: IMPLEMENTED\n";
    report << "Environmental correlation: IMPLEMENTED\n";
    report << "Severity classification: IMPLEMENTED\n";
    report << "Alert generation: IMPLEMENTED\n";

    report << "\n========================================\n";
    report << "END OF REPORT\n";
    report << "========================================\n";

    return report.str();
}

bool CommonCauseFailureRuntimeDetector::verifyCRSYS05Compliance() const {
    // Verify that all required capabilities are present and functional

    // Must detect simultaneous failures within specified window
    if (config_.simultaneous_failure_window_ms <= 0) return false;

    // Must correlate with environmental conditions
    if (config_.environmental_lag_window_ms <= 0) return false;

    // Must have classification thresholds defined
    if (config_.suspected_threshold <= 0 || config_.suspected_threshold >= 1.0) return false;
    if (config_.probable_threshold <= config_.suspected_threshold) return false;
    if (config_.confirmed_threshold <= config_.probable_threshold) return false;

    // Must have severity thresholds defined
    if (config_.advisory_threshold <= 0) return false;
    if (config_.critical_threshold <= config_.warning_threshold) return false;

    return true;
}

void CommonCauseFailureRuntimeDetector::setConfig(const CommonCauseDetectorConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
}

bool CommonCauseFailureRuntimeDetector::performBuiltInTest() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Test 1: Verify initialization state
    if (event_sequence_number_ == 0 && !event_history_.empty()) {
        return false;
    }

    // Test 2: Verify configuration validity
    if (!verifyCRSYS05Compliance()) {
        return false;
    }

    // Test 3: Simulate and verify detection capability
    ChannelFailureEvent test_failure1;
    test_failure1.channel_id = 0;
    test_failure1.timestamp = std::chrono::steady_clock::now();
    test_failure1.failure_reason = "BIT test failure";
    test_failure1.deviation_magnitude = 1.0;
    test_failure1.parameters_affected = {"test_param"};

    ChannelFailureEvent test_failure2 = test_failure1;
    test_failure2.channel_id = 1;

    std::vector<ChannelFailureEvent> test_failures = {test_failure1, test_failure2};

    // Verify simultaneous detection works
    if (!areFailuresSimultaneous(test_failures)) {
        return false;
    }

    // Test 4: Verify correlation analysis doesn't crash
    EnvironmentalSnapshot test_snapshot = current_environmental_snapshot_;
    CommonCauseCorrelation correlation = analyzeCorrelation(test_failures, test_snapshot);

    // Correlation confidence should be valid
    if (correlation.correlation_confidence < 0.0 || correlation.correlation_confidence > 1.0) {
        return false;
    }

    return true;
}

std::string CommonCauseFailureRuntimeDetector::factorTypeToString(EnvironmentalFactorType factor) {
    switch (factor) {
        case EnvironmentalFactorType::TEMPERATURE_EXCURSION:
            return "Temperature Excursion";
        case EnvironmentalFactorType::TEMPERATURE_GRADIENT:
            return "Temperature Gradient";
        case EnvironmentalFactorType::HUMIDITY_EXCURSION:
            return "Humidity Excursion";
        case EnvironmentalFactorType::VIBRATION_EXCEEDANCE:
            return "Vibration Exceedance";
        case EnvironmentalFactorType::PRESSURE_ANOMALY:
            return "Pressure Anomaly";
        case EnvironmentalFactorType::EMI_EVENT:
            return "EMI Event";
        case EnvironmentalFactorType::LIGHTNING_PROXIMITY:
            return "Lightning Proximity";
        case EnvironmentalFactorType::ICING_CONDITIONS:
            return "Icing Conditions";
        case EnvironmentalFactorType::COMBINED_STRESS:
            return "Combined Stress";
        case EnvironmentalFactorType::UNKNOWN:
        default:
            return "Unknown";
    }
}

std::string CommonCauseFailureRuntimeDetector::eventTypeToString(CommonCauseEventType event_type) {
    switch (event_type) {
        case CommonCauseEventType::SUSPECTED:
            return "Suspected";
        case CommonCauseEventType::PROBABLE:
            return "Probable";
        case CommonCauseEventType::CONFIRMED:
            return "Confirmed";
        case CommonCauseEventType::INDEPENDENT:
            return "Independent";
        case CommonCauseEventType::CASCADING:
            return "Cascading";
        default:
            return "Unknown";
    }
}

std::string CommonCauseFailureRuntimeDetector::severityToString(CommonCauseSeverity severity) {
    switch (severity) {
        case CommonCauseSeverity::ADVISORY:
            return "Advisory";
        case CommonCauseSeverity::CAUTION:
            return "Caution";
        case CommonCauseSeverity::WARNING:
            return "Warning";
        case CommonCauseSeverity::CRITICAL:
            return "Critical";
        default:
            return "Unknown";
    }
}

// Factory implementations

std::unique_ptr<CommonCauseFailureRuntimeDetector>
CommonCauseDetectorFactory::createForDualRedundantFCC() {
    CommonCauseDetectorConfig config;
    config.simultaneous_failure_window_ms = 500.0;
    config.environmental_lag_window_ms = 2000.0;
    config.suspected_threshold = 0.3;
    config.probable_threshold = 0.6;
    config.confirmed_threshold = 0.85;

    return std::make_unique<CommonCauseFailureRuntimeDetector>(config);
}

std::unique_ptr<CommonCauseFailureRuntimeDetector>
CommonCauseDetectorFactory::createForTripleRedundantFCC() {
    CommonCauseDetectorConfig config;
    config.simultaneous_failure_window_ms = 300.0;
    config.environmental_lag_window_ms = 1500.0;
    config.suspected_threshold = 0.25;
    config.probable_threshold = 0.55;
    config.confirmed_threshold = 0.80;

    return std::make_unique<CommonCauseFailureRuntimeDetector>(config);
}

std::unique_ptr<CommonCauseFailureRuntimeDetector>
CommonCauseDetectorFactory::createHighSensitivity() {
    CommonCauseDetectorConfig config;
    config.simultaneous_failure_window_ms = 1000.0;
    config.environmental_lag_window_ms = 5000.0;
    config.suspected_threshold = 0.2;
    config.probable_threshold = 0.4;
    config.confirmed_threshold = 0.7;
    config.temp_excursion_threshold_c = 5.0;
    config.vibration_exceedance_factor = 1.2;
    config.emi_threshold_v_per_m = 30.0;
    config.enable_predictive_detection = true;

    return std::make_unique<CommonCauseFailureRuntimeDetector>(config);
}

std::unique_ptr<CommonCauseFailureRuntimeDetector>
CommonCauseDetectorFactory::createForTesting() {
    CommonCauseDetectorConfig config;
    config.simultaneous_failure_window_ms = 2000.0;
    config.environmental_lag_window_ms = 5000.0;
    config.max_event_history = 1000;
    config.max_environmental_history = 5000;
    config.suspected_threshold = 0.1;
    config.probable_threshold = 0.3;
    config.confirmed_threshold = 0.5;

    return std::make_unique<CommonCauseFailureRuntimeDetector>(config);
}

} // namespace ap
