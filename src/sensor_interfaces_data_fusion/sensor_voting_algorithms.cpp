#include "sensor_voting_algorithms.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <set>

namespace ap {

SensorVotingAlgorithms::SensorVotingAlgorithms() {
    // Initialize performance metrics
    performance_metrics_["total_votes"] = 0.0;
    performance_metrics_["outliers_detected"] = 0.0;
    performance_metrics_["degraded_votes"] = 0.0;
    performance_metrics_["failed_votes"] = 0.0;
    performance_metrics_["avg_confidence"] = 0.0;
    performance_metrics_["avg_voting_time_us"] = 0.0;
    
    // Default outlier detector using modified Z-score
    outlier_detector_ = [this](double value, const std::vector<double>& all_values) -> bool {
        if (all_values.size() < 3) return false;
        
        // Calculate median
        std::vector<double> sorted = all_values;
        std::sort(sorted.begin(), sorted.end());
        double median = sorted[sorted.size() / 2];
        
        // Calculate MAD (Median Absolute Deviation)
        std::vector<double> deviations;
        for (double v : all_values) {
            deviations.push_back(std::abs(v - median));
        }
        std::sort(deviations.begin(), deviations.end());
        double mad = deviations[deviations.size() / 2];
        
        // Modified Z-score
        double modified_z_score = 0.6745 * (value - median) / mad;
        
        // Threshold of 3.5 for outlier detection
        return std::abs(modified_z_score) > 3.5;
    };
}

StatusCode SensorVotingAlgorithms::initialize(const VotingConfiguration& config) {
    AP_REQUIREMENT_TRACE("SENSORS-3.1.1", "Initialize voting algorithms for redundant sensor management");
    
    config_ = config;
    voting_history_.clear();
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
               "Sensor voting algorithms initialized with threshold: " + 
               std::to_string(config.threshold_percent) + "%");
    
    return StatusCode::OK;
}

SensorVotingAlgorithms::VotingResult 
SensorVotingAlgorithms::simpleAverageVoting(const std::vector<SensorMeasurement>& measurements) {
    auto start_time = std::chrono::steady_clock::now();
    VotingResult result;
    result.algorithm_used = VotingAlgorithm::SIMPLE_AVERAGE;
    result.voting_time = start_time;
    
    if (measurements.empty()) {
        result.rejection_reason = "No measurements available";
        return result;
    }
    
    // Filter valid measurements
    std::vector<SensorMeasurement> valid_measurements;
    for (const auto& m : measurements) {
        if (m.is_valid && m.health != SensorHealth::FAILED) {
            valid_measurements.push_back(m);
            result.valid_sensors.push_back(m.sensor_id);
        } else {
            result.rejected_sensors.push_back(m.sensor_id);
        }
    }
    
    if (valid_measurements.empty()) {
        result.rejection_reason = "No valid measurements";
        result.degraded_mode = true;
        return result;
    }
    
    // Calculate simple average
    double sum = 0.0;
    for (const auto& m : valid_measurements) {
        sum += m.value;
    }
    result.voted_value = sum / valid_measurements.size();
    
    // Calculate confidence
    result.confidence = calculateConfidence(valid_measurements, result.voted_value, 
                                          VotingAlgorithm::SIMPLE_AVERAGE);
    
    // Calculate uncertainty
    result.uncertainty = computeUncertainty(valid_measurements, result.voted_value);
    
    // Check if degraded
    result.degraded_mode = (valid_measurements.size() < measurements.size()) ||
                          (result.confidence < config_.min_confidence_required);
    
    auto end_time = std::chrono::steady_clock::now();
    result.voting_duration_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    recordVotingMetrics(result, measurements);
    return result;
}

SensorVotingAlgorithms::VotingResult 
SensorVotingAlgorithms::weightedAverageVoting(const std::vector<SensorMeasurement>& measurements) {
    auto start_time = std::chrono::steady_clock::now();
    VotingResult result;
    result.algorithm_used = VotingAlgorithm::WEIGHTED_AVERAGE;
    result.voting_time = start_time;
    
    if (measurements.empty()) {
        result.rejection_reason = "No measurements available";
        return result;
    }
    
    // Filter and weight measurements
    std::vector<SensorMeasurement> valid_measurements;
    std::vector<double> weights;
    
    for (const auto& m : measurements) {
        if (m.is_valid && m.health != SensorHealth::FAILED) {
            valid_measurements.push_back(m);
            result.valid_sensors.push_back(m.sensor_id);
            
            // Weight based on quality factor and health
            double weight = m.quality_factor;
            if (m.health == SensorHealth::DEGRADED) {
                weight *= 0.5; // Reduce weight for degraded sensors
            }
            if (m.health == SensorHealth::QUESTIONABLE) {
                weight *= 0.25; // Further reduce for questionable sensors
            }
            weights.push_back(weight);
        } else {
            result.rejected_sensors.push_back(m.sensor_id);
        }
    }
    
    if (valid_measurements.empty() || weights.empty()) {
        result.rejection_reason = "No valid measurements";
        result.degraded_mode = true;
        return result;
    }
    
    // Normalize weights
    double weight_sum = std::accumulate(weights.begin(), weights.end(), 0.0);
    if (weight_sum <= 0.0) {
        // Fall back to simple average if weights are invalid
        return simpleAverageVoting(measurements);
    }
    
    for (auto& w : weights) {
        w /= weight_sum;
    }
    
    // Calculate weighted average
    result.voted_value = 0.0;
    for (size_t i = 0; i < valid_measurements.size(); ++i) {
        result.voted_value += valid_measurements[i].value * weights[i];
    }
    
    // Calculate confidence
    result.confidence = calculateConfidence(valid_measurements, result.voted_value, 
                                          VotingAlgorithm::WEIGHTED_AVERAGE);
    
    // Adjust confidence based on weight distribution
    double max_weight = *std::max_element(weights.begin(), weights.end());
    if (max_weight > 0.8) {
        // If one sensor dominates, reduce confidence
        result.confidence *= 0.8;
    }
    
    result.uncertainty = computeUncertainty(valid_measurements, result.voted_value);
    result.degraded_mode = (valid_measurements.size() < measurements.size()) ||
                          (result.confidence < config_.min_confidence_required);
    
    auto end_time = std::chrono::steady_clock::now();
    result.voting_duration_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    recordVotingMetrics(result, measurements);
    return result;
}

SensorVotingAlgorithms::VotingResult 
SensorVotingAlgorithms::medianSelectVoting(const std::vector<SensorMeasurement>& measurements) {
    auto start_time = std::chrono::steady_clock::now();
    VotingResult result;
    result.algorithm_used = VotingAlgorithm::MEDIAN_SELECT;
    result.voting_time = start_time;
    
    if (measurements.size() < 3) {
        result.rejection_reason = "Median voting requires at least 3 sensors";
        result.degraded_mode = true;
        return result;
    }
    
    // Collect valid measurements
    std::vector<double> values;
    std::vector<SensorMeasurement> valid_measurements;
    
    for (const auto& m : measurements) {
        if (m.is_valid && m.health != SensorHealth::FAILED) {
            values.push_back(m.value);
            valid_measurements.push_back(m);
            result.valid_sensors.push_back(m.sensor_id);
        } else {
            result.rejected_sensors.push_back(m.sensor_id);
        }
    }
    
    if (values.size() < 3) {
        result.rejection_reason = "Insufficient valid measurements for median";
        result.degraded_mode = true;
        return result;
    }
    
    // Calculate median
    std::sort(values.begin(), values.end());
    size_t mid = values.size() / 2;
    
    if (values.size() % 2 == 0) {
        result.voted_value = (values[mid - 1] + values[mid]) / 2.0;
    } else {
        result.voted_value = values[mid];
    }
    
    // Calculate confidence - higher with odd number of sensors
    result.confidence = calculateConfidence(valid_measurements, result.voted_value, 
                                          VotingAlgorithm::MEDIAN_SELECT);
    
    if (values.size() % 2 == 1) {
        result.confidence *= 1.1; // Boost confidence for true median
    }
    
    result.uncertainty = computeUncertainty(valid_measurements, result.voted_value);
    result.degraded_mode = (valid_measurements.size() < measurements.size());
    
    auto end_time = std::chrono::steady_clock::now();
    result.voting_duration_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    recordVotingMetrics(result, measurements);
    return result;
}

SensorVotingAlgorithms::VotingResult 
SensorVotingAlgorithms::majorityVoting(const std::vector<SensorMeasurement>& measurements) {
    auto start_time = std::chrono::steady_clock::now();
    VotingResult result;
    result.algorithm_used = VotingAlgorithm::MAJORITY_VOTE;
    result.voting_time = start_time;
    
    if (measurements.size() < 3) {
        result.rejection_reason = "Majority voting requires at least 3 sensors";
        result.degraded_mode = true;
        return result;
    }
    
    // Collect valid measurements
    std::vector<SensorMeasurement> valid_measurements;
    for (const auto& m : measurements) {
        if (m.is_valid && m.health != SensorHealth::FAILED) {
            valid_measurements.push_back(m);
        } else {
            result.rejected_sensors.push_back(m.sensor_id);
        }
    }
    
    if (valid_measurements.size() < 3) {
        result.rejection_reason = "Insufficient valid measurements for majority voting";
        result.degraded_mode = true;
        return result;
    }
    
    // Find pairs that agree
    auto agreement_pairs = findAgreementPairs(valid_measurements);
    
    if (agreement_pairs.empty()) {
        // No agreement found, fall back to median
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                      "No sensor agreement found, falling back to median voting");
        return medianSelectVoting(measurements);
    }
    
    // Count votes for each sensor
    std::vector<int> votes(valid_measurements.size(), 0);
    for (const auto& pair : agreement_pairs) {
        votes[pair.first]++;
        votes[pair.second]++;
    }
    
    // Find sensors with most votes
    int max_votes = *std::max_element(votes.begin(), votes.end());
    std::vector<size_t> majority_sensors;
    
    for (size_t i = 0; i < votes.size(); ++i) {
        if (votes[i] == max_votes) {
            majority_sensors.push_back(i);
            result.valid_sensors.push_back(valid_measurements[i].sensor_id);
        }
    }
    
    // Calculate voted value from majority sensors
    double sum = 0.0;
    for (size_t idx : majority_sensors) {
        sum += valid_measurements[idx].value;
    }
    result.voted_value = sum / majority_sensors.size();
    
    // Higher confidence with more agreement
    result.confidence = static_cast<double>(majority_sensors.size()) / valid_measurements.size();
    result.confidence *= calculateConfidence(valid_measurements, result.voted_value, 
                                           VotingAlgorithm::MAJORITY_VOTE);
    
    result.uncertainty = computeUncertainty(valid_measurements, result.voted_value);
    result.degraded_mode = (majority_sensors.size() < valid_measurements.size() / 2);
    
    auto end_time = std::chrono::steady_clock::now();
    result.voting_duration_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    recordVotingMetrics(result, measurements);
    return result;
}

SensorVotingAlgorithms::VotingResult 
SensorVotingAlgorithms::midValueSelect(const std::vector<SensorMeasurement>& measurements) {
    AP_REQUIREMENT_TRACE("SENSORS-3.1.3", "Mid-value select for triplex sensor systems");
    
    auto start_time = std::chrono::steady_clock::now();
    VotingResult result;
    result.algorithm_used = VotingAlgorithm::MEDIAN_SELECT; // Mid-value is median for 3 sensors
    result.voting_time = start_time;
    
    if (measurements.size() != 3) {
        result.rejection_reason = "Mid-value select requires exactly 3 sensors";
        result.degraded_mode = true;
        return result;
    }
    
    // Check validity
    std::vector<std::pair<double, std::string>> value_pairs;
    for (const auto& m : measurements) {
        if (m.is_valid && m.health != SensorHealth::FAILED) {
            value_pairs.push_back({m.value, m.sensor_id});
        } else {
            result.rejected_sensors.push_back(m.sensor_id);
        }
    }
    
    if (value_pairs.size() != 3) {
        // If any sensor failed, use remaining sensors
        if (value_pairs.size() == 2) {
            // Average of two
            result.voted_value = (value_pairs[0].first + value_pairs[1].first) / 2.0;
            result.valid_sensors = {value_pairs[0].second, value_pairs[1].second};
            result.confidence = 0.7; // Reduced confidence
            result.degraded_mode = true;
        } else if (value_pairs.size() == 1) {
            // Single sensor
            result.voted_value = value_pairs[0].first;
            result.valid_sensors = {value_pairs[0].second};
            result.confidence = 0.5; // Low confidence
            result.degraded_mode = true;
        } else {
            result.rejection_reason = "All sensors failed";
            return result;
        }
    } else {
        // Normal operation with 3 sensors
        std::sort(value_pairs.begin(), value_pairs.end());
        result.voted_value = value_pairs[1].first; // Middle value
        result.valid_sensors = {value_pairs[1].second};
        
        // Check if other sensors agree within threshold
        bool lower_agrees = valuesAgree(value_pairs[0].first, value_pairs[1].first, 
                                       config_.threshold_percent);
        bool upper_agrees = valuesAgree(value_pairs[1].first, value_pairs[2].first, 
                                       config_.threshold_percent);
        
        if (lower_agrees) result.valid_sensors.push_back(value_pairs[0].second);
        if (upper_agrees) result.valid_sensors.push_back(value_pairs[2].second);
        
        // High confidence if all agree, medium if 2 agree, low otherwise
        if (lower_agrees && upper_agrees) {
            result.confidence = 0.95;
        } else if (lower_agrees || upper_agrees) {
            result.confidence = 0.85;
        } else {
            result.confidence = 0.7;
        }
    }
    
    result.uncertainty = computeUncertainty(measurements, result.voted_value);
    
    auto end_time = std::chrono::steady_clock::now();
    result.voting_duration_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    recordVotingMetrics(result, measurements);
    return result;
}

SensorVotingAlgorithms::VotingResult 
SensorVotingAlgorithms::faultTolerantAverage(const std::vector<SensorMeasurement>& measurements) {
    auto start_time = std::chrono::steady_clock::now();
    VotingResult result;
    result.algorithm_used = VotingAlgorithm::WEIGHTED_AVERAGE; // Fault-tolerant is weighted
    result.voting_time = start_time;
    
    if (measurements.empty()) {
        result.rejection_reason = "No measurements available";
        return result;
    }
    
    // Detect and remove outliers
    auto outlier_indices = detectOutliers(measurements);
    
    std::vector<SensorMeasurement> valid_measurements;
    for (size_t i = 0; i < measurements.size(); ++i) {
        const auto& m = measurements[i];
        
        if (m.is_valid && m.health != SensorHealth::FAILED &&
            std::find(outlier_indices.begin(), outlier_indices.end(), i) == outlier_indices.end()) {
            valid_measurements.push_back(m);
            result.valid_sensors.push_back(m.sensor_id);
        } else {
            result.rejected_sensors.push_back(m.sensor_id);
            if (std::find(outlier_indices.begin(), outlier_indices.end(), i) != outlier_indices.end()) {
                result.rejection_reason += m.sensor_id + " (outlier); ";
            }
        }
    }
    
    if (valid_measurements.size() < config_.min_valid_sensors) {
        result.rejection_reason = "Too many sensors rejected";
        result.degraded_mode = true;
        return result;
    }
    
    // Calculate trimmed mean
    double sum = 0.0;
    for (const auto& m : valid_measurements) {
        sum += m.value;
    }
    result.voted_value = sum / valid_measurements.size();
    
    result.confidence = calculateConfidence(valid_measurements, result.voted_value, 
                                          VotingAlgorithm::WEIGHTED_AVERAGE);
    
    // Reduce confidence based on rejected sensors
    double rejection_ratio = static_cast<double>(result.rejected_sensors.size()) / measurements.size();
    result.confidence *= (1.0 - 0.5 * rejection_ratio);
    
    result.uncertainty = computeUncertainty(valid_measurements, result.voted_value);
    result.degraded_mode = !outlier_indices.empty() || 
                          (valid_measurements.size() < measurements.size());
    
    auto end_time = std::chrono::steady_clock::now();
    result.voting_duration_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    recordVotingMetrics(result, measurements);
    return result;
}

SensorVotingAlgorithms::VotingResult 
SensorVotingAlgorithms::byzantineVoting(const std::vector<SensorMeasurement>& measurements) {
    AP_REQUIREMENT_TRACE("SENSORS-3.1.4", "Byzantine fault-tolerant voting for critical sensors");
    
    auto start_time = std::chrono::steady_clock::now();
    VotingResult result;
    result.algorithm_used = VotingAlgorithm::MAJORITY_VOTE;
    result.voting_time = start_time;
    
    size_t n = measurements.size();
    if (n < 4) {
        result.rejection_reason = "Byzantine voting requires at least 4 sensors";
        result.degraded_mode = true;
        return result;
    }
    
    // Byzantine fault tolerance: can tolerate up to (n-1)/3 faults
    size_t max_faults = (n - 1) / 3;
    
    // Collect valid measurements
    std::vector<SensorMeasurement> valid_measurements;
    for (const auto& m : measurements) {
        if (m.is_valid) {
            valid_measurements.push_back(m);
        }
    }
    
    if (valid_measurements.size() < n - max_faults) {
        result.rejection_reason = "Too many sensor failures for Byzantine tolerance";
        result.degraded_mode = true;
        return result;
    }
    
    // Sort measurements by value
    std::sort(valid_measurements.begin(), valid_measurements.end(),
              [](const SensorMeasurement& a, const SensorMeasurement& b) {
                  return a.value < b.value;
              });
    
    // Remove f lowest and f highest values (where f = max_faults)
    size_t trim_count = std::min(max_faults, valid_measurements.size() / 4);
    
    std::vector<SensorMeasurement> trimmed_measurements;
    for (size_t i = trim_count; i < valid_measurements.size() - trim_count; ++i) {
        trimmed_measurements.push_back(valid_measurements[i]);
        result.valid_sensors.push_back(valid_measurements[i].sensor_id);
    }
    
    // Average remaining values
    double sum = 0.0;
    for (const auto& m : trimmed_measurements) {
        sum += m.value;
    }
    result.voted_value = sum / trimmed_measurements.size();
    
    // Calculate confidence based on agreement
    double variance = 0.0;
    for (const auto& m : trimmed_measurements) {
        variance += std::pow(m.value - result.voted_value, 2);
    }
    variance /= trimmed_measurements.size();
    
    // High confidence if low variance
    result.confidence = 1.0 / (1.0 + std::sqrt(variance));
    result.confidence *= static_cast<double>(trimmed_measurements.size()) / n;
    
    result.uncertainty = std::sqrt(variance);
    result.degraded_mode = (trimmed_measurements.size() < n - max_faults);
    
    auto end_time = std::chrono::steady_clock::now();
    result.voting_duration_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    recordVotingMetrics(result, measurements);
    return result;
}

SensorVotingAlgorithms::VotingResult 
SensorVotingAlgorithms::twoOutOfThreeVoting(const std::vector<SensorMeasurement>& measurements) {
    auto start_time = std::chrono::steady_clock::now();
    VotingResult result;
    result.algorithm_used = VotingAlgorithm::MAJORITY_VOTE;
    result.voting_time = start_time;
    
    if (measurements.size() != 3) {
        result.rejection_reason = "2oo3 voting requires exactly 3 sensors";
        result.degraded_mode = true;
        return result;
    }
    
    // Check each pair for agreement
    std::vector<std::pair<size_t, size_t>> agreeing_pairs;
    
    for (size_t i = 0; i < 3; ++i) {
        for (size_t j = i + 1; j < 3; ++j) {
            if (measurements[i].is_valid && measurements[j].is_valid &&
                measurements[i].health != SensorHealth::FAILED &&
                measurements[j].health != SensorHealth::FAILED) {
                
                if (valuesAgree(measurements[i].value, measurements[j].value, 
                               config_.threshold_percent)) {
                    agreeing_pairs.push_back({i, j});
                }
            }
        }
    }
    
    if (agreeing_pairs.empty()) {
        // No agreement, system fault
        result.rejection_reason = "No sensor pair agreement in 2oo3 voting";
        result.degraded_mode = true;
        
        // Use mid-value as last resort
        return midValueSelect(measurements);
    }
    
    // Use first agreeing pair
    auto& pair = agreeing_pairs[0];
    result.voted_value = (measurements[pair.first].value + measurements[pair.second].value) / 2.0;
    result.valid_sensors.push_back(measurements[pair.first].sensor_id);
    result.valid_sensors.push_back(measurements[pair.second].sensor_id);
    
    // Third sensor is rejected
    for (size_t i = 0; i < 3; ++i) {
        if (i != pair.first && i != pair.second) {
            result.rejected_sensors.push_back(measurements[i].sensor_id);
        }
    }
    
    // Confidence based on agreement quality
    double diff_percent = std::abs(measurements[pair.first].value - measurements[pair.second].value) / 
                         result.voted_value * 100.0;
    result.confidence = 1.0 - (diff_percent / config_.threshold_percent);
    result.confidence = std::max(0.7, std::min(1.0, result.confidence));
    
    result.uncertainty = computeUncertainty(measurements, result.voted_value);
    result.degraded_mode = (agreeing_pairs.size() == 1); // Only one pair agrees
    
    auto end_time = std::chrono::steady_clock::now();
    result.voting_duration_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    recordVotingMetrics(result, measurements);
    return result;
}

SensorVotingAlgorithms::VotingResult 
SensorVotingAlgorithms::adaptiveVoting(const std::vector<SensorMeasurement>& measurements,
                                       RedundancyLevel redundancy_level,
                                       std::optional<double> absolute_tolerance) {
    // Select appropriate algorithm based on redundancy level and sensor count
    size_t valid_count = 0;
    const SensorMeasurement* first_valid = nullptr;
    const SensorMeasurement* second_valid = nullptr;
    for (const auto& m : measurements) {
        if (m.is_valid && m.health != SensorHealth::FAILED) {
            if (valid_count == 0) first_valid = &m;
            if (valid_count == 1) second_valid = &m;
            valid_count++;
        }
    }

    if (valid_count == 2) {
        const bool agree = absolute_tolerance
            ? measurementsAgreeWithinTolerance(
                  first_valid->value, second_valid->value, *absolute_tolerance)
            : valuesAgree(first_valid->value, second_valid->value,
                          config_.threshold_percent);
        if (!agree) {
            VotingResult rejected;
            const auto start_time = std::chrono::steady_clock::now();
            rejected.algorithm_used = VotingAlgorithm::WEIGHTED_AVERAGE;
            rejected.voting_time = start_time;
            rejected.degraded_mode = true;
            rejected.unresolved_disagreement = true;
            rejected.rejection_reason =
                "Two sensors disagree and no independent evidence identifies a faulty source";
            for (const auto& measurement : measurements) {
                rejected.rejected_sensors.push_back(measurement.sensor_id);
            }
            rejected.voting_duration_us =
                std::chrono::duration<double, std::micro>(
                    std::chrono::steady_clock::now() - start_time).count();
            recordVotingMetrics(rejected, measurements);
            return rejected;
        }
    }
    
    VotingResult result;
    
    switch (redundancy_level) {
        case RedundancyLevel::SIMPLEX:
            if (valid_count >= 1) {
                result = weightedAverageVoting(measurements);
            }
            break;
            
        case RedundancyLevel::DUPLEX:
            if (valid_count == 2 || valid_count == 1) {
                result = weightedAverageVoting(measurements);
            } else if (valid_count > 2) {
                result = faultTolerantAverage(measurements);
            }
            break;
            
        case RedundancyLevel::TRIPLEX:
            if (valid_count >= 3) {
                // Try 2oo3 first for safety systems
                result = twoOutOfThreeVoting(measurements);
                if (result.confidence < config_.min_confidence_required) {
                    // Fall back to mid-value select
                    result = midValueSelect(measurements);
                }
            } else if (valid_count == 2) {
                result = weightedAverageVoting(measurements);
            }
            break;
            
        case RedundancyLevel::QUADRUPLEX:
            if (valid_count >= 4) {
                // Use Byzantine voting for maximum fault tolerance
                result = byzantineVoting(measurements);
            } else if (valid_count >= 3) {
                result = majorityVoting(measurements);
            } else if (valid_count >= 2) {
                result = faultTolerantAverage(measurements);
            }
            break;
    }
    
    // If no algorithm was suitable
    if (result.valid_sensors.empty() && valid_count > 0) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION,
                      "Adaptive voting falling back to quality weighted fusion");
        result = weightedAverageVoting(measurements);
    }
    
    return result;
}

bool SensorVotingAlgorithms::measurementsAgreeWithinTolerance(
    double first, double second, double tolerance) noexcept {
    return std::isfinite(first) && std::isfinite(second) &&
           std::isfinite(tolerance) && tolerance >= 0.0 &&
           std::abs(first - second) <= tolerance;
}

bool SensorVotingAlgorithms::angularMeasurementsAgreeWithinTolerance(
    double first, double second, double tolerance) noexcept {
    return std::isfinite(first) && std::isfinite(second) &&
           std::isfinite(tolerance) && tolerance >= 0.0 &&
           std::abs(std::remainder(first - second, 360.0)) <= tolerance;
}

SensorVotingAlgorithms::VotingResult 
SensorVotingAlgorithms::analyticalVoting(const std::vector<SensorMeasurement>& measurements,
                                        double analytical_estimate) {
    auto start_time = std::chrono::steady_clock::now();
    VotingResult result;
    result.algorithm_used = VotingAlgorithm::ANALYTICAL_REDUNDANCY;
    result.voting_time = start_time;
    
    // First get sensor-only vote
    VotingResult sensor_vote;
    if (measurements.size() >= 3) {
        sensor_vote = majorityVoting(measurements);
    } else if (measurements.size() >= 2) {
        sensor_vote = faultTolerantAverage(measurements);
    } else {
        sensor_vote = simpleAverageVoting(measurements);
    }
    
    if (!config_.enable_analytical_backup) {
        return sensor_vote;
    }
    
    // Check if analytical estimate agrees with sensors
    bool analytical_agrees = false;
    if (!sensor_vote.valid_sensors.empty()) {
        analytical_agrees = valuesAgree(sensor_vote.voted_value, analytical_estimate, 
                                       config_.threshold_percent * 2.0); // More tolerance
    }
    
    if (sensor_vote.confidence >= config_.min_confidence_required && analytical_agrees) {
        // High confidence in sensors and analytical model agrees
        result = sensor_vote;
        result.confidence = std::min(1.0, result.confidence * 1.1); // Boost confidence
    } else if (sensor_vote.confidence < 0.5 || sensor_vote.degraded_mode) {
        // Low confidence in sensors, weight analytical model more
        if (!sensor_vote.valid_sensors.empty()) {
            result.voted_value = 0.3 * sensor_vote.voted_value + 0.7 * analytical_estimate;
            result.valid_sensors = sensor_vote.valid_sensors;
            result.confidence = 0.6; // Medium confidence
        } else {
            // No valid sensors, use analytical only
            result.voted_value = analytical_estimate;
            result.confidence = 0.4; // Low confidence
            result.rejection_reason = "Using analytical model only";
        }
        result.degraded_mode = true;
    } else {
        // Normal confidence, blend based on agreement
        double blend_factor = analytical_agrees ? 0.2 : 0.1;
        result.voted_value = (1.0 - blend_factor) * sensor_vote.voted_value + 
                            blend_factor * analytical_estimate;
        result.valid_sensors = sensor_vote.valid_sensors;
        result.confidence = sensor_vote.confidence * (analytical_agrees ? 1.0 : 0.9);
        result.degraded_mode = sensor_vote.degraded_mode;
    }
    
    result.uncertainty = computeUncertainty(measurements, result.voted_value);
    
    auto end_time = std::chrono::steady_clock::now();
    result.voting_duration_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    recordVotingMetrics(result, measurements);
    return result;
}

// Private helper methods

std::vector<size_t> 
SensorVotingAlgorithms::detectOutliers(const std::vector<SensorMeasurement>& measurements) const {
    std::vector<size_t> outlier_indices;
    
    if (measurements.size() < 3) {
        return outlier_indices;
    }
    
    // Collect all values
    std::vector<double> values;
    for (const auto& m : measurements) {
        if (m.is_valid) {
            values.push_back(m.value);
        }
    }
    
    if (values.size() < 3) {
        return outlier_indices;
    }
    
    // Use configured outlier detector
    for (size_t i = 0; i < measurements.size(); ++i) {
        if (measurements[i].is_valid && 
            outlier_detector_(measurements[i].value, values)) {
            outlier_indices.push_back(i);
        }
    }
    
    return outlier_indices;
}

bool SensorVotingAlgorithms::checkConsistency(const std::vector<SensorMeasurement>& measurements) const {
    if (measurements.size() < 2) {
        return true;
    }
    
    // Check time consistency
    auto max_time = std::max_element(measurements.begin(), measurements.end(),
                                    [](const SensorMeasurement& a, const SensorMeasurement& b) {
                                        return a.timestamp < b.timestamp;
                                    })->timestamp;
    
    auto min_time = std::min_element(measurements.begin(), measurements.end(),
                                    [](const SensorMeasurement& a, const SensorMeasurement& b) {
                                        return a.timestamp < b.timestamp;
                                    })->timestamp;
    
    auto time_spread = std::chrono::duration<double, std::milli>(max_time - min_time).count();
    
    return time_spread <= config_.time_consistency_window_ms;
}

std::vector<double> 
SensorVotingAlgorithms::calculateWeights(const std::vector<SensorMeasurement>& measurements) const {
    std::vector<double> weights;
    
    for (const auto& m : measurements) {
        double weight = 0.0;
        
        if (m.is_valid) {
            weight = m.quality_factor;
            
            // Adjust weight based on health
            switch (m.health) {
                case SensorHealth::HEALTHY:
                    weight *= 1.0;
                    break;
                case SensorHealth::DEGRADED:
                    weight *= 0.7;
                    break;
                case SensorHealth::QUESTIONABLE:
                    weight *= 0.4;
                    break;
                case SensorHealth::MAINTENANCE_REQUIRED:
                    weight *= 0.6;
                    break;
                default:
                    weight = 0.0;
                    break;
            }
            
            // Adjust weight based on uncertainty
            if (m.uncertainty > 0) {
                weight *= 1.0 / (1.0 + m.uncertainty);
            }
        }
        
        weights.push_back(weight);
    }
    
    return weights;
}

std::vector<std::pair<size_t, size_t>> 
SensorVotingAlgorithms::findAgreementPairs(const std::vector<SensorMeasurement>& measurements) const {
    std::vector<std::pair<size_t, size_t>> pairs;
    
    for (size_t i = 0; i < measurements.size(); ++i) {
        for (size_t j = i + 1; j < measurements.size(); ++j) {
            if (valuesAgree(measurements[i].value, measurements[j].value, config_.threshold_percent)) {
                pairs.push_back({i, j});
            }
        }
    }
    
    return pairs;
}

bool SensorVotingAlgorithms::valuesAgree(double v1, double v2, double threshold_percent) const {
    double avg = (v1 + v2) / 2.0;
    if (std::abs(avg) < 1e-6) {
        return std::abs(v1 - v2) < 1e-6;
    }
    
    double diff_percent = std::abs(v1 - v2) / std::abs(avg) * 100.0;
    return diff_percent <= threshold_percent;
}

double SensorVotingAlgorithms::calculateConfidence(const std::vector<SensorMeasurement>& valid_measurements,
                                                  double voted_value, 
                                                  VotingAlgorithm algorithm) const {
    if (valid_measurements.empty()) {
        return 0.0;
    }
    
    double confidence = 1.0;
    
    // Factor 1: Number of valid sensors
    double sensor_factor = static_cast<double>(valid_measurements.size()) / 
                          static_cast<double>(std::max(size_t(3), valid_measurements.size()));
    confidence *= sensor_factor;
    
    // Factor 2: Agreement between sensors
    double variance = 0.0;
    for (const auto& m : valid_measurements) {
        variance += std::pow(m.value - voted_value, 2);
    }
    variance /= valid_measurements.size();
    double std_dev = std::sqrt(variance);
    
    double reference_value = std::max(1.0, std::abs(voted_value));
    double agreement_factor = 1.0 / (1.0 + std_dev / reference_value);
    confidence *= agreement_factor;
    
    // Factor 3: Sensor health
    double health_factor = 0.0;
    for (const auto& m : valid_measurements) {
        switch (m.health) {
            case SensorHealth::HEALTHY:
                health_factor += 1.0;
                break;
            case SensorHealth::DEGRADED:
                health_factor += 0.7;
                break;
            case SensorHealth::QUESTIONABLE:
                health_factor += 0.4;
                break;
            default:
                health_factor += 0.2;
                break;
        }
    }
    health_factor /= valid_measurements.size();
    confidence *= health_factor;
    
    // Factor 4: Algorithm-specific adjustments
    switch (algorithm) {
        case VotingAlgorithm::MAJORITY_VOTE:
        case VotingAlgorithm::ANALYTICAL_REDUNDANCY:
            confidence *= 1.1; // Boost for sophisticated algorithms
            break;
        case VotingAlgorithm::SIMPLE_AVERAGE:
            confidence *= 0.9; // Reduce for simple algorithms
            break;
        default:
            break;
    }
    
    return std::max(0.0, std::min(1.0, confidence));
}

double SensorVotingAlgorithms::computeUncertainty(const std::vector<SensorMeasurement>& measurements,
                                                 double voted_value) const {
    if (measurements.empty()) {
        return std::numeric_limits<double>::max();
    }
    
    // Combine measurement uncertainties
    double combined_uncertainty = 0.0;
    int valid_count = 0;
    
    for (const auto& m : measurements) {
        if (m.is_valid && m.health != SensorHealth::FAILED) {
            combined_uncertainty += m.uncertainty * m.uncertainty;
            valid_count++;
        }
    }
    
    if (valid_count == 0) {
        return std::numeric_limits<double>::max();
    }
    
    // Root-sum-square combination
    combined_uncertainty = std::sqrt(combined_uncertainty) / std::sqrt(valid_count);
    
    // Add voting uncertainty based on spread
    double max_val = std::numeric_limits<double>::lowest();
    double min_val = std::numeric_limits<double>::max();
    
    for (const auto& m : measurements) {
        if (m.is_valid && m.health != SensorHealth::FAILED) {
            max_val = std::max(max_val, m.value);
            min_val = std::min(min_val, m.value);
        }
    }
    
    double spread_uncertainty = (max_val - min_val) / (2.0 * std::sqrt(3.0)); // Uniform distribution assumption
    
    return std::sqrt(combined_uncertainty * combined_uncertainty + 
                    spread_uncertainty * spread_uncertainty);
}

void SensorVotingAlgorithms::recordVotingMetrics(const VotingResult& result,
                                                const std::vector<SensorMeasurement>& measurements) {
    performance_metrics_["total_votes"] += 1.0;
    
    if (!result.rejected_sensors.empty()) {
        performance_metrics_["outliers_detected"] += result.rejected_sensors.size();
    }
    
    if (result.degraded_mode) {
        performance_metrics_["degraded_votes"] += 1.0;
    }
    
    if (result.valid_sensors.empty()) {
        performance_metrics_["failed_votes"] += 1.0;
    }
    
    // Update average confidence (running average)
    double n = performance_metrics_["total_votes"];
    performance_metrics_["avg_confidence"] = 
        ((n - 1) * performance_metrics_["avg_confidence"] + result.confidence) / n;
    
    // Update average voting time
    performance_metrics_["avg_voting_time_us"] = 
        ((n - 1) * performance_metrics_["avg_voting_time_us"] + result.voting_duration_us) / n;
    
    // Store in history
    voting_history_.push_back(result);
    if (voting_history_.size() > MAX_HISTORY_SIZE) {
        voting_history_.erase(voting_history_.begin());
    }
}

VotingAlgorithm SensorVotingAlgorithms::getRecommendedAlgorithm(RedundancyLevel redundancy_level,
                                                               bool critical_phase) const {
    switch (redundancy_level) {
        case RedundancyLevel::SIMPLEX:
            return VotingAlgorithm::SIMPLE_AVERAGE;
            
        case RedundancyLevel::DUPLEX:
            return critical_phase ? VotingAlgorithm::ANALYTICAL_REDUNDANCY : 
                                  VotingAlgorithm::WEIGHTED_AVERAGE;
            
        case RedundancyLevel::TRIPLEX:
            return critical_phase ? VotingAlgorithm::MAJORITY_VOTE : 
                                  VotingAlgorithm::MEDIAN_SELECT;
            
        case RedundancyLevel::QUADRUPLEX:
            return VotingAlgorithm::MAJORITY_VOTE; // Byzantine for ultra-critical
            
        default:
            return VotingAlgorithm::SIMPLE_AVERAGE;
    }
}

bool SensorVotingAlgorithms::validateVotingResult(const VotingResult& result) const {
    // Check confidence meets requirements
    if (result.confidence < config_.min_confidence_required) {
        return false;
    }
    
    // Check enough sensors contributed
    if (static_cast<int>(result.valid_sensors.size()) < config_.min_valid_sensors) {
        return false;
    }
    
    // Check uncertainty is reasonable
    if (result.uncertainty > result.voted_value * 0.1) { // 10% uncertainty threshold
        return false;
    }
    
    return true;
}

std::unordered_map<std::string, double> SensorVotingAlgorithms::getPerformanceMetrics() const {
    return performance_metrics_;
}

void SensorVotingAlgorithms::setOutlierDetector(
    std::function<bool(double, const std::vector<double>&)> detector) {
    outlier_detector_ = detector;
}

// Specialized voting implementations

SensorVotingAlgorithms::VotingResult 
SpecializedSensorVoting::airDataVoting(const std::vector<SensorMeasurement>& airspeed_measurements,
                                      const std::vector<SensorMeasurement>& altitude_measurements) {
    thread_local SensorVotingAlgorithms voter;
    thread_local bool initialized = false;
    if (!initialized) {
        SensorVotingAlgorithms::VotingConfiguration config;
        config.threshold_percent = 3.0;
        voter.initialize(config);
        initialized = true;
    }

    // Vote on airspeed
    auto airspeed_result = voter.majorityVoting(airspeed_measurements);

    // Vote on altitude
    auto altitude_result = voter.majorityVoting(altitude_measurements);

    // Cross-check using atmospheric model
    // At higher altitudes, airspeed indicators read lower
    // This is simplified, real implementation would use full atmospheric model

    SensorVotingAlgorithms::VotingResult combined_result;
    combined_result.voted_value = airspeed_result.voted_value;
    combined_result.confidence = std::min(airspeed_result.confidence, altitude_result.confidence);
    combined_result.valid_sensors = airspeed_result.valid_sensors;
    combined_result.algorithm_used = VotingAlgorithm::ANALYTICAL_REDUNDANCY;
    
    return combined_result;
}

SensorVotingAlgorithms::VotingResult 
SpecializedSensorVoting::aoaVoting(const std::vector<SensorMeasurement>& aoa_measurements,
                                  bool near_stall_condition) {
    thread_local SensorVotingAlgorithms voter;
    thread_local bool initialized = false;
    if (!initialized) {
        SensorVotingAlgorithms::VotingConfiguration config;
        config.threshold_percent = 2.0;
        config.min_valid_sensors = 2;
        voter.initialize(config);
        initialized = true;
    }

    SensorVotingAlgorithms::VotingResult result;
    
    if (near_stall_condition) {
        // Use most conservative (highest) AoA value for safety
        double max_aoa = std::numeric_limits<double>::lowest();
        std::string max_sensor;
        
        for (const auto& m : aoa_measurements) {
            if (m.is_valid && m.health != SensorHealth::FAILED) {
                if (m.value > max_aoa) {
                    max_aoa = m.value;
                    max_sensor = m.sensor_id;
                }
            }
        }
        
        if (max_aoa > std::numeric_limits<double>::lowest()) {
            result.voted_value = max_aoa;
            result.valid_sensors.push_back(max_sensor);
            result.confidence = 0.9; // High confidence in conservative approach
            result.algorithm_used = VotingAlgorithm::ANALYTICAL_REDUNDANCY;
            result.rejection_reason = "Using most conservative AoA for stall protection";
        }
    } else {
        // Normal voting
        result = voter.twoOutOfThreeVoting(aoa_measurements);
    }
    
    return result;
}

} // namespace ap
