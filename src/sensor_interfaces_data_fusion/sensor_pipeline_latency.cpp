#include "sensor_pipeline_latency.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "performance_metrics.h"
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>
#include <cmath>

namespace ap {

SensorPipelineLatency::SensorPipelineLatency()
    : tracing_enabled_(false),
      next_token_(1) {
}

SensorPipelineLatency::~SensorPipelineLatency() {
    // Clean up any resources
}

StatusCode SensorPipelineLatency::initialize(
    std::shared_ptr<SensorInterface> sensor_interface,
    const LatencyAlertConfig& config) {
    
    AP_REQUIREMENT_TRACE("SENSORS-3.2", "Initialize sensor pipeline latency measurement");
    AP_REQUIREMENT_TRACE("TIMING-3.2.1", "End-to-end latency shall be < 50ms");
    
    if (!sensor_interface) {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, "Invalid sensor interface for latency tracking");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    sensor_interface_ = sensor_interface;
    config_ = config;
    
    // Clear any existing data
    latency_statistics_.clear();
    latency_history_.clear();
    active_measurements_.clear();
    violations_.clear();
    consecutive_violations_.clear();
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
               std::string("Sensor pipeline latency tracking initialized with thresholds: ") +
               "warning=" + std::to_string(config.warning_threshold_ms) + "ms, " +
               "error=" + std::to_string(config.error_threshold_ms) + "ms");
    
    return StatusCode::OK;
}

uint64_t SensorPipelineLatency::startMeasurement(
    const std::string& sensor_id, MeasurementPoint point) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    uint64_t token = generateToken();
    
    ActiveMeasurement measurement;
    measurement.token = token;
    measurement.sensor_id = sensor_id;
    measurement.point = point;
    measurement.start_time = std::chrono::steady_clock::now();
    
    active_measurements_[token] = measurement;
    
    if (tracing_enabled_) {
        AP_LOG_DEBUG(Subsystem::SENSOR_INTERFACE,
                    "Started latency measurement for " + sensor_id + 
                    " at point " + std::to_string(static_cast<int>(point)) +
                    " with token " + std::to_string(token));
    }
    
    return token;
}

double SensorPipelineLatency::stopMeasurement(
    uint64_t token, const std::string& sensor_id, MeasurementPoint point) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = active_measurements_.find(token);
    if (it == active_measurements_.end()) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                      "Invalid measurement token: " + std::to_string(token));
        return -1.0;
    }
    
    const ActiveMeasurement& measurement = it->second;
    
    // Validate measurement
    if (measurement.sensor_id != sensor_id || measurement.point != point) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                      "Measurement mismatch for token: " + std::to_string(token));
        active_measurements_.erase(it);
        return -1.0;
    }
    
    // Calculate latency
    auto end_time = std::chrono::steady_clock::now();
    auto duration = end_time - measurement.start_time;
    double latency_ms = std::chrono::duration<double, std::milli>(duration).count();
    
    // Remove from active measurements
    active_measurements_.erase(it);
    
    // Update statistics
    updateStatistics(sensor_id, point, latency_ms);
    
    // Check for violations
    checkForViolations(sensor_id, point, latency_ms);
    
    // Record metric
    AP_RECORD_METRIC(MetricType::LATENCY, latency_ms, 
                     MetricUnit::MILLISECONDS, sensor_id, 
                     "pipeline_" + std::to_string(static_cast<int>(point)));
    
    if (tracing_enabled_) {
        AP_LOG_DEBUG(Subsystem::SENSOR_INTERFACE,
                    "Completed latency measurement for " + sensor_id + 
                    " at point " + std::to_string(static_cast<int>(point)) +
                    ": " + std::to_string(latency_ms) + " ms");
    }
    
    return latency_ms;
}

void SensorPipelineLatency::recordLatency(
    const std::string& sensor_id, MeasurementPoint point, double latency_ms) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    updateStatistics(sensor_id, point, latency_ms);
    checkForViolations(sensor_id, point, latency_ms);
    
    AP_RECORD_METRIC(MetricType::LATENCY, latency_ms, 
                     MetricUnit::MILLISECONDS, sensor_id, 
                     "pipeline_" + std::to_string(static_cast<int>(point)));
}

SensorPipelineLatency::LatencyStatistics 
SensorPipelineLatency::getLatencyStatistics(
    const std::string& sensor_id, MeasurementPoint point) const {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto sensor_it = latency_statistics_.find(sensor_id);
    if (sensor_it == latency_statistics_.end()) {
        return LatencyStatistics();
    }
    
    auto point_it = sensor_it->second.find(point);
    if (point_it == sensor_it->second.end()) {
        return LatencyStatistics();
    }
    
    return point_it->second;
}

SensorPipelineLatency::PipelineBreakdown 
SensorPipelineLatency::getPipelineBreakdown(const std::string& sensor_id) const {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    PipelineBreakdown breakdown;
    breakdown.sensor_type = sensor_id;
    breakdown.measurement_time = std::chrono::steady_clock::now();
    breakdown.total_latency_ms = 0.0;
    breakdown.critical_path = false;
    
    auto sensor_it = latency_statistics_.find(sensor_id);
    if (sensor_it == latency_statistics_.end()) {
        return breakdown;
    }
    
    // Collect stage latencies
    for (const auto& [point, stats] : sensor_it->second) {
        if (point != MeasurementPoint::TOTAL_END_TO_END) {
            breakdown.stage_latencies_ms[point] = stats.current_latency_ms;
            breakdown.total_latency_ms += stats.current_latency_ms;
        }
    }
    
    // Check if on critical path
    auto total_it = sensor_it->second.find(MeasurementPoint::TOTAL_END_TO_END);
    if (total_it != sensor_it->second.end()) {
        breakdown.critical_path = total_it->second.current_latency_ms > 
                                config_.warning_threshold_ms;
    }
    
    // Identify bottlenecks
    breakdown.bottlenecks = identifyBottlenecks(breakdown.stage_latencies_ms);
    
    return breakdown;
}

std::unordered_map<std::string, std::vector<SensorPipelineLatency::LatencyViolation>>
SensorPipelineLatency::getLatencyViolations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return violations_;
}

bool SensorPipelineLatency::meetsTimingRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    for (const auto& [sensor_id, points] : latency_statistics_) {
        auto total_it = points.find(MeasurementPoint::TOTAL_END_TO_END);
        if (total_it != points.end()) {
            if (!total_it->second.meets_requirements) {
                return false;
            }
        }
        
        // Check fault detection timing
        auto fault_it = points.find(MeasurementPoint::FAULT_DETECTION);
        if (fault_it != points.end()) {
            if (fault_it->second.max_latency_ms > FAULT_DETECTION_REQUIREMENT_MS) {
                return false;
            }
        }
    }
    
    return true;
}

std::unordered_map<SensorPipelineLatency::MeasurementPoint, double>
SensorPipelineLatency::getWCETAnalysis() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::unordered_map<MeasurementPoint, double> wcet;
    
    // Aggregate worst-case times across all sensors
    for (const auto& [sensor_id, points] : latency_statistics_) {
        for (const auto& [point, stats] : points) {
            auto wcet_it = wcet.find(point);
            if (wcet_it == wcet.end()) {
                wcet[point] = stats.max_latency_ms;
            } else {
                wcet[point] = std::max(wcet[point], stats.max_latency_ms);
            }
        }
    }
    
    return wcet;
}

void SensorPipelineLatency::setLatencyTracingEnabled(bool enable) {
    tracing_enabled_ = enable;
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
               "Latency tracing " + std::string(enable ? "enabled" : "disabled"));
}

void SensorPipelineLatency::setViolationCallback(
    std::function<void(const LatencyViolation&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callback_ = callback;
}

std::string SensorPipelineLatency::generateLatencyReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::stringstream report;
    report << "=== SENSOR PIPELINE LATENCY REPORT ===" << std::endl;
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() 
           << std::endl;
    report << "Requirements: End-to-end < " << LATENCY_REQUIREMENT_MS << " ms, "
           << "Fault detection < " << FAULT_DETECTION_REQUIREMENT_MS << " ms" << std::endl;
    report << std::endl;
    
    // Summary
    report << "SUMMARY:" << std::endl;
    bool all_meet_requirements = true;
    double worst_case_latency = 0.0;
    std::string worst_case_sensor;
    
    for (const auto& [sensor_id, points] : latency_statistics_) {
        auto total_it = points.find(MeasurementPoint::TOTAL_END_TO_END);
        if (total_it != points.end()) {
            const auto& stats = total_it->second;
            
            report << "  " << sensor_id << ": "
                   << "Current=" << std::fixed << std::setprecision(2) 
                   << stats.current_latency_ms << " ms, "
                   << "Max=" << stats.max_latency_ms << " ms, "
                   << "95%ile=" << stats.percentile_95_ms << " ms";
            
            if (!stats.meets_requirements) {
                report << " [VIOLATION]";
                all_meet_requirements = false;
            }
            report << std::endl;
            
            if (stats.max_latency_ms > worst_case_latency) {
                worst_case_latency = stats.max_latency_ms;
                worst_case_sensor = sensor_id;
            }
        }
    }
    
    report << std::endl;
    report << "Overall Status: " << (all_meet_requirements ? "PASS" : "FAIL") << std::endl;
    report << "Worst Case: " << worst_case_sensor << " at " 
           << worst_case_latency << " ms" << std::endl;
    report << std::endl;
    
    // Detailed breakdown for each sensor
    report << "DETAILED PIPELINE BREAKDOWN:" << std::endl;
    for (const auto& [sensor_id, points] : latency_statistics_) {
        report << std::endl;
        report << "Sensor: " << sensor_id << std::endl;
        
        // Get pipeline breakdown
        auto breakdown = getPipelineBreakdown(sensor_id);
        
        // Stage latencies
        report << "  Stage Latencies:" << std::endl;
        for (const auto& [point, latency] : breakdown.stage_latencies_ms) {
            std::string point_name = getMeasurementPointName(point);
            report << "    " << std::left << std::setw(25) << point_name << ": "
                   << std::right << std::setw(8) << std::fixed << std::setprecision(2)
                   << latency << " ms";
            
            // Show percentage of total
            if (breakdown.total_latency_ms > 0) {
                double percentage = (latency / breakdown.total_latency_ms) * 100.0;
                report << " (" << std::setw(5) << std::setprecision(1) 
                       << percentage << "%)";
            }
            report << std::endl;
        }
        
        // Bottlenecks
        if (!breakdown.bottlenecks.empty()) {
            report << "  Bottlenecks: ";
            for (const auto& bottleneck : breakdown.bottlenecks) {
                report << bottleneck << " ";
            }
            report << std::endl;
        }
        
        // Statistics
        auto total_it = points.find(MeasurementPoint::TOTAL_END_TO_END);
        if (total_it != points.end()) {
            const auto& stats = total_it->second;
            report << "  Statistics:" << std::endl;
            report << "    Sample Count: " << stats.sample_count << std::endl;
            report << "    Min/Avg/Max: " << stats.min_latency_ms << " / "
                   << stats.avg_latency_ms << " / " << stats.max_latency_ms << " ms"
                   << std::endl;
            report << "    Std Dev: " << stats.std_dev_ms << " ms" << std::endl;
            report << "    95%/99%ile: " << stats.percentile_95_ms << " / "
                   << stats.percentile_99_ms << " ms" << std::endl;
        }
    }
    
    // Violations
    if (!violations_.empty()) {
        report << std::endl;
        report << "TIMING VIOLATIONS:" << std::endl;
        for (const auto& [sensor_id, sensor_violations] : violations_) {
            report << "  " << sensor_id << ":" << std::endl;
            for (const auto& violation : sensor_violations) {
                report << "    - " << violation.violation_type << " at "
                       << getMeasurementPointName(violation.measurement_point)
                       << ": " << violation.measured_latency_ms << " ms > "
                       << violation.threshold_ms << " ms" << std::endl;
                if (!violation.probable_cause.empty()) {
                    report << "      Cause: " << violation.probable_cause << std::endl;
                }
            }
        }
    }
    
    // WCET Analysis
    report << std::endl;
    report << "WORST-CASE EXECUTION TIME (WCET) ANALYSIS:" << std::endl;
    auto wcet = getWCETAnalysis();
    double total_wcet = 0.0;
    for (const auto& [point, time] : wcet) {
        if (point != MeasurementPoint::TOTAL_END_TO_END) {
            report << "  " << std::left << std::setw(25) << getMeasurementPointName(point)
                   << ": " << std::right << std::setw(8) << std::fixed 
                   << std::setprecision(2) << time << " ms" << std::endl;
            total_wcet += time;
        }
    }
    report << "  " << std::string(35, '-') << std::endl;
    report << "  Total WCET: " << total_wcet << " ms" << std::endl;
    
    // Timing margin
    double margin = getTimingMargin();
    report << std::endl;
    report << "TIMING MARGIN: " << std::fixed << std::setprecision(1) 
           << (100.0 - margin) << "% (using " << margin << "% of budget)" << std::endl;
    
    return report.str();
}

void SensorPipelineLatency::resetStatistics(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (sensor_id.empty()) {
        // Reset all
        latency_statistics_.clear();
        latency_history_.clear();
        violations_.clear();
        consecutive_violations_.clear();
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Reset all latency statistics");
    } else {
        // Reset specific sensor
        latency_statistics_.erase(sensor_id);
        latency_history_.erase(sensor_id);
        violations_.erase(sensor_id);
        consecutive_violations_.erase(sensor_id);
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                   "Reset latency statistics for sensor: " + sensor_id);
    }
}

double SensorPipelineLatency::getTimingMargin() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    double max_usage = 0.0;
    
    for (const auto& [sensor_id, points] : latency_statistics_) {
        auto total_it = points.find(MeasurementPoint::TOTAL_END_TO_END);
        if (total_it != points.end()) {
            double usage = (total_it->second.percentile_95_ms / LATENCY_REQUIREMENT_MS) * 100.0;
            max_usage = std::max(max_usage, usage);
        }
    }
    
    return max_usage;
}

// Private methods

void SensorPipelineLatency::updateStatistics(
    const std::string& sensor_id, MeasurementPoint point, double latency_ms) {
    
    auto& stats = latency_statistics_[sensor_id][point];
    
    // Update basic statistics
    stats.current_latency_ms = latency_ms;
    stats.min_latency_ms = std::min(stats.min_latency_ms, latency_ms);
    stats.max_latency_ms = std::max(stats.max_latency_ms, latency_ms);
    stats.last_update = std::chrono::steady_clock::now();
    
    // Update running average
    double old_avg = stats.avg_latency_ms;
    stats.sample_count++;
    stats.avg_latency_ms = old_avg + (latency_ms - old_avg) / stats.sample_count;
    
    // Update standard deviation (Welford's algorithm)
    if (stats.sample_count > 1) {
        double delta = latency_ms - old_avg;
        double delta2 = latency_ms - stats.avg_latency_ms;
        double variance = ((stats.sample_count - 1) * stats.std_dev_ms * stats.std_dev_ms + 
                          delta * delta2) / stats.sample_count;
        stats.std_dev_ms = std::sqrt(variance);
    }
    
    // Update history for percentile calculation
    auto& history = latency_history_[sensor_id][point];
    history.push_back(latency_ms);
    if (history.size() > MAX_HISTORY_SIZE) {
        history.pop_front();
    }
    
    // Update percentiles
    updatePercentiles(sensor_id, point);
    
    // Check requirements
    if (point == MeasurementPoint::TOTAL_END_TO_END) {
        stats.meets_requirements = latency_ms <= LATENCY_REQUIREMENT_MS;
    } else if (point == MeasurementPoint::FAULT_DETECTION) {
        stats.meets_requirements = latency_ms <= FAULT_DETECTION_REQUIREMENT_MS;
    } else {
        stats.meets_requirements = true; // No specific requirement for other stages
    }
}

void SensorPipelineLatency::checkForViolations(
    const std::string& sensor_id, MeasurementPoint point, double latency_ms) {
    
    LatencyViolation violation;
    violation.sensor_id = sensor_id;
    violation.measurement_point = point;
    violation.measured_latency_ms = latency_ms;
    violation.violation_time = std::chrono::steady_clock::now();
    
    bool has_violation = false;
    
    // Check against thresholds
    if (latency_ms > config_.critical_threshold_ms) {
        violation.violation_type = "critical";
        violation.threshold_ms = config_.critical_threshold_ms;
        violation.probable_cause = "Severe system overload or hardware fault";
        violation.recommended_action = "Immediate investigation required";
        has_violation = true;
    } else if (latency_ms > config_.error_threshold_ms) {
        violation.violation_type = "error";
        violation.threshold_ms = config_.error_threshold_ms;
        violation.probable_cause = "System overload or resource contention";
        violation.recommended_action = "Reduce system load or optimize processing";
        has_violation = true;
    } else if (latency_ms > config_.warning_threshold_ms) {
        violation.violation_type = "warning";
        violation.threshold_ms = config_.warning_threshold_ms;
        violation.probable_cause = "Approaching timing limits";
        violation.recommended_action = "Monitor system performance";
        has_violation = true;
    }
    
    if (has_violation) {
        // Update consecutive violation count
        consecutive_violations_[sensor_id]++;
        
        // Check if we should raise alert
        if (consecutive_violations_[sensor_id] >= config_.consecutive_violations_for_alert) {
            violations_[sensor_id].push_back(violation);
            
            // Limit violation history
            if (violations_[sensor_id].size() > 100) {
                violations_[sensor_id].erase(violations_[sensor_id].begin());
            }
            
            // Call violation callback if configured
            if (config_.enable_realtime_alerts && violation_callback_) {
                violation_callback_(violation);
            }
            
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                          "Latency " + violation.violation_type + " for " + 
                          sensor_id + ": " + std::to_string(latency_ms) + " ms");
        }
    } else {
        // Reset consecutive count on good measurement
        consecutive_violations_[sensor_id] = 0;
    }
}

void SensorPipelineLatency::updatePercentiles(
    const std::string& sensor_id, MeasurementPoint point) {
    
    auto& history = latency_history_[sensor_id][point];
    if (history.size() < 10) {
        return; // Not enough samples
    }
    
    // Create sorted copy
    std::vector<double> sorted_history(history.begin(), history.end());
    std::sort(sorted_history.begin(), sorted_history.end());
    
    auto& stats = latency_statistics_[sensor_id][point];
    
    // Calculate percentiles
    size_t idx_95 = static_cast<size_t>(sorted_history.size() * 0.95);
    size_t idx_99 = static_cast<size_t>(sorted_history.size() * 0.99);
    
    stats.percentile_95_ms = sorted_history[idx_95];
    stats.percentile_99_ms = sorted_history[idx_99];
}

std::vector<std::string> SensorPipelineLatency::identifyBottlenecks(
    const std::unordered_map<MeasurementPoint, double>& stage_latencies) const {
    
    std::vector<std::string> bottlenecks;
    
    if (stage_latencies.empty()) {
        return bottlenecks;
    }
    
    // Calculate total and average
    double total = 0.0;
    for (const auto& [point, latency] : stage_latencies) {
        total += latency;
    }
    
    double average = total / stage_latencies.size();
    double threshold = average * 2.0; // Stage taking 2x average is bottleneck
    
    // Identify stages exceeding threshold
    for (const auto& [point, latency] : stage_latencies) {
        if (latency > threshold) {
            bottlenecks.push_back(getMeasurementPointName(point));
        }
    }
    
    // If no clear bottleneck, identify top contributor
    if (bottlenecks.empty() && !stage_latencies.empty()) {
        auto max_it = std::max_element(stage_latencies.begin(), stage_latencies.end(),
                                      [](const auto& a, const auto& b) {
                                          return a.second < b.second;
                                      });
        bottlenecks.push_back(getMeasurementPointName(max_it->first));
    }
    
    return bottlenecks;
}

uint64_t SensorPipelineLatency::generateToken() {
    return next_token_.fetch_add(1, std::memory_order_relaxed);
}

std::string SensorPipelineLatency::getMeasurementPointName(MeasurementPoint point) const {
    switch (point) {
        case MeasurementPoint::SENSOR_HARDWARE_READ:
            return "Sensor Hardware Read";
        case MeasurementPoint::DRIVER_PROCESSING:
            return "Driver Processing";
        case MeasurementPoint::HAL_INTERFACE:
            return "HAL Interface";
        case MeasurementPoint::DATA_VALIDATION:
            return "Data Validation";
        case MeasurementPoint::FAULT_DETECTION:
            return "Fault Detection";
        case MeasurementPoint::REDUNDANCY_VOTING:
            return "Redundancy Voting";
        case MeasurementPoint::DATA_FUSION:
            return "Data Fusion";
        case MeasurementPoint::OUTPUT_FORMATTING:
            return "Output Formatting";
        case MeasurementPoint::INTERFACE_DELIVERY:
            return "Interface Delivery";
        case MeasurementPoint::TOTAL_END_TO_END:
            return "Total End-to-End";
        default:
            return "Unknown";
    }
}

} // namespace ap