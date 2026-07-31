/**
 * @file sensor_pipeline_end_to_end_latency.cpp
 * @brief Implementation of formal end-to-end sensor pipeline latency measurement
 */

#include "../../include/sensor_pipeline_end_to_end_latency.h"
#include "../../include/logger.h"
#include "../../include/subsystem_errors.h"
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>
#include <cmath>

namespace autopilot {
namespace sensors {

EndToEndSensorPipelineLatency::EndToEndSensorPipelineLatency(const EndToEndLatencyConfig& config)
    : config_(config) {

    AP_LOG_INFO(ap::Subsystem::SENSOR_INTERFACE, "Initializing end-to-end sensor pipeline latency measurement");
    AP_LOG_INFO(ap::Subsystem::SENSOR_INTERFACE, "DO-178C requirement: < " +
                std::to_string(config.max_end_to_end_latency_ms) + "ms end-to-end");

    // Initialize certification evidence
    certification_evidence_.evidence_start_time = std::chrono::system_clock::now();
    certification_evidence_.meets_latency_requirement = true;

    // History will be managed as a rolling deque (no pre-allocation needed)
}

EndToEndSensorPipelineLatency::~EndToEndSensorPipelineLatency() {
    // Clean up any active measurements
    if (!active_cycles_.empty()) {
        AP_LOG_WARNING(ap::Subsystem::SENSOR_INTERFACE,
                      "Destroying latency tracker with " +
                      std::to_string(active_cycles_.size()) + " active cycles");
    }
}

uint64_t EndToEndSensorPipelineLatency::startSensorCycle(const std::string& sensor_type) {
    uint64_t cycle_id = next_cycle_id_.fetch_add(1);

    std::lock_guard<std::mutex> lock(mutex_);

    SensorCycleLatency cycle;
    cycle.cycle_id = cycle_id;
    cycle.sensor_type = sensor_type;
    cycle.raw_sensor_read_start = std::chrono::steady_clock::now();

    active_cycles_[cycle_id] = cycle;

    if (detailed_breakdown_enabled_) {
        AP_LOG_DEBUG(ap::Subsystem::SENSOR_INTERFACE, "Started sensor cycle " +
                    std::to_string(cycle_id) + " for " + sensor_type);
    }

    return cycle_id;
}

void EndToEndSensorPipelineLatency::markRawSensorReadComplete(uint64_t cycle_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_cycles_.find(cycle_id);
    if (it != active_cycles_.end()) {
        it->second.raw_sensor_read_complete = std::chrono::steady_clock::now();
        it->second.hardware_read_latency_ms = std::chrono::duration<double, std::milli>(
            it->second.raw_sensor_read_complete - it->second.raw_sensor_read_start).count();
    }
}

void EndToEndSensorPipelineLatency::markDriverProcessingComplete(uint64_t cycle_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_cycles_.find(cycle_id);
    if (it != active_cycles_.end()) {
        it->second.driver_processing_complete = std::chrono::steady_clock::now();
        if (it->second.raw_sensor_read_complete.time_since_epoch().count() > 0) {
            it->second.driver_processing_latency_ms = std::chrono::duration<double, std::milli>(
                it->second.driver_processing_complete - it->second.raw_sensor_read_complete).count();
        }
    }
}

void EndToEndSensorPipelineLatency::markValidationComplete(uint64_t cycle_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_cycles_.find(cycle_id);
    if (it != active_cycles_.end()) {
        it->second.validation_complete = std::chrono::steady_clock::now();
        if (it->second.driver_processing_complete.time_since_epoch().count() > 0) {
            it->second.validation_latency_ms = std::chrono::duration<double, std::milli>(
                it->second.validation_complete - it->second.driver_processing_complete).count();
        }
    }
}

void EndToEndSensorPipelineLatency::markFaultDetectionComplete(uint64_t cycle_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_cycles_.find(cycle_id);
    if (it != active_cycles_.end()) {
        it->second.fault_detection_complete = std::chrono::steady_clock::now();
        if (it->second.validation_complete.time_since_epoch().count() > 0) {
            it->second.fault_detection_latency_ms = std::chrono::duration<double, std::milli>(
                it->second.fault_detection_complete - it->second.validation_complete).count();
        }
    }
}

void EndToEndSensorPipelineLatency::markFusionInputReady(uint64_t cycle_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_cycles_.find(cycle_id);
    if (it != active_cycles_.end()) {
        it->second.fusion_input_ready = std::chrono::steady_clock::now();
        it->second.pre_fusion_latency_ms = std::chrono::duration<double, std::milli>(
            it->second.fusion_input_ready - it->second.raw_sensor_read_start).count();
    }
}

void EndToEndSensorPipelineLatency::markFusionProcessingComplete(uint64_t cycle_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_cycles_.find(cycle_id);
    if (it != active_cycles_.end()) {
        it->second.fusion_processing_complete = std::chrono::steady_clock::now();
        if (it->second.fusion_input_ready.time_since_epoch().count() > 0) {
            it->second.fusion_processing_latency_ms = std::chrono::duration<double, std::milli>(
                it->second.fusion_processing_complete - it->second.fusion_input_ready).count();
        }
    }
}

void EndToEndSensorPipelineLatency::markOutputAvailable(uint64_t cycle_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_cycles_.find(cycle_id);
    if (it != active_cycles_.end()) {
        it->second.output_available = std::chrono::steady_clock::now();
        if (it->second.fusion_processing_complete.time_since_epoch().count() > 0) {
            it->second.output_formatting_latency_ms = std::chrono::duration<double, std::milli>(
                it->second.output_available - it->second.fusion_processing_complete).count();
        }
    }
}

double EndToEndSensorPipelineLatency::completeSensorCycle(uint64_t cycle_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_cycles_.find(cycle_id);
    if (it == active_cycles_.end()) {
        AP_LOG_WARNING(ap::Subsystem::SENSOR_INTERFACE, "Attempted to complete unknown cycle: " +
                      std::to_string(cycle_id));
        return -1.0;
    }

    SensorCycleLatency cycle = it->second;

    // Ensure output is marked as available
    if (cycle.output_available.time_since_epoch().count() == 0) {
        cycle.output_available = std::chrono::steady_clock::now();
    }

    // Calculate total end-to-end latency
    cycle.total_end_to_end_latency_ms = std::chrono::duration<double, std::milli>(
        cycle.output_available - cycle.raw_sensor_read_start).count();

    // Check if meets requirement
    cycle.meets_requirement = cycle.total_end_to_end_latency_ms <= config_.max_end_to_end_latency_ms;

    // Remove from active cycles
    active_cycles_.erase(it);

    // Add to history
    cycle_history_.push_back(cycle);
    if (cycle_history_.size() > config_.measurement_history_size) {
        cycle_history_.pop_front();
    }

    // Update statistics
    updateStatistics(cycle);

    // Check for violations
    checkForViolations(cycle);

    // Update certification evidence
    if (config_.collect_certification_evidence) {
        updateCertificationEvidence(cycle);
    }

    if (detailed_breakdown_enabled_) {
        AP_LOG_DEBUG(ap::Subsystem::SENSOR_INTERFACE,
                    "Completed cycle " + std::to_string(cycle_id) +
                    " for " + cycle.sensor_type +
                    ": " + std::to_string(cycle.total_end_to_end_latency_ms) + "ms");
    }

    return cycle.total_end_to_end_latency_ms;
}

uint64_t EndToEndSensorPipelineLatency::startFusionCycle() {
    uint64_t fusion_cycle_id = next_fusion_cycle_id_.fetch_add(1);

    std::lock_guard<std::mutex> lock(mutex_);

    FusionCycleLatency fusion_cycle;
    fusion_cycle.fusion_cycle_id = fusion_cycle_id;
    fusion_cycle.cycle_start = std::chrono::steady_clock::now();

    active_fusion_cycles_[fusion_cycle_id] = fusion_cycle;

    return fusion_cycle_id;
}

void EndToEndSensorPipelineLatency::markTimeSynchronizationComplete(
    uint64_t fusion_cycle_id, double latency_ms) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_fusion_cycles_.find(fusion_cycle_id);
    if (it != active_fusion_cycles_.end()) {
        it->second.time_synchronization_ms = latency_ms;
    }
}

void EndToEndSensorPipelineLatency::markKalmanPredictionComplete(
    uint64_t fusion_cycle_id, double latency_ms) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_fusion_cycles_.find(fusion_cycle_id);
    if (it != active_fusion_cycles_.end()) {
        it->second.kalman_prediction_ms = latency_ms;
    }
}

void EndToEndSensorPipelineLatency::markMeasurementUpdateComplete(
    uint64_t fusion_cycle_id, double latency_ms) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_fusion_cycles_.find(fusion_cycle_id);
    if (it != active_fusion_cycles_.end()) {
        it->second.measurement_update_ms = latency_ms;
    }
}

void EndToEndSensorPipelineLatency::markStateCorrectionComplete(
    uint64_t fusion_cycle_id, double latency_ms) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_fusion_cycles_.find(fusion_cycle_id);
    if (it != active_fusion_cycles_.end()) {
        it->second.state_correction_ms = latency_ms;
    }
}

double EndToEndSensorPipelineLatency::completeFusionCycle(uint64_t fusion_cycle_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_fusion_cycles_.find(fusion_cycle_id);
    if (it == active_fusion_cycles_.end()) {
        return -1.0;
    }

    FusionCycleLatency fusion_cycle = it->second;
    fusion_cycle.cycle_end = std::chrono::steady_clock::now();

    // Calculate total fusion latency
    fusion_cycle.total_fusion_latency_ms =
        fusion_cycle.time_synchronization_ms +
        fusion_cycle.kalman_prediction_ms +
        fusion_cycle.measurement_update_ms +
        fusion_cycle.state_correction_ms +
        fusion_cycle.output_generation_ms;

    // Analyze critical path
    analyzeCriticalPath(fusion_cycle);

    // Remove from active and add to history
    active_fusion_cycles_.erase(it);
    fusion_history_.push_back(fusion_cycle);
    if (fusion_history_.size() > config_.measurement_history_size) {
        fusion_history_.pop_front();
    }

    return fusion_cycle.total_fusion_latency_ms;
}

EndToEndLatencyCertificationEvidence::LatencyStatistics
EndToEndSensorPipelineLatency::getLatencyStatistics(const std::string& sensor_type) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (sensor_type.empty()) {
        return certification_evidence_.overall_statistics;
    } else {
        auto it = sensor_statistics_.find(sensor_type);
        if (it != sensor_statistics_.end()) {
            return it->second;
        } else {
            return EndToEndLatencyCertificationEvidence::LatencyStatistics();
        }
    }
}

std::vector<SensorCycleLatency> EndToEndSensorPipelineLatency::getRecentCycles(
    size_t count, const std::string& sensor_type) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<SensorCycleLatency> result;

    // Iterate from most recent
    auto it = cycle_history_.rbegin();
    while (it != cycle_history_.rend() && result.size() < count) {
        if (sensor_type.empty() || it->sensor_type == sensor_type) {
            result.push_back(*it);
        }
        ++it;
    }

    return result;
}

bool EndToEndSensorPipelineLatency::meetsTimingRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return certification_evidence_.meets_latency_requirement;
}

std::map<std::string, double> EndToEndSensorPipelineLatency::getWorstCaseAnalysis() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, double> wcet;

    // Analyze worst case for each sensor type
    for (const auto& [sensor_type, stats] : sensor_statistics_) {
        wcet[sensor_type] = stats.max_latency_ms;
    }

    // Overall worst case
    wcet["OVERALL"] = certification_evidence_.worst_case_latency_ms;

    return wcet;
}

EndToEndLatencyCertificationEvidence
EndToEndSensorPipelineLatency::getCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);

    EndToEndLatencyCertificationEvidence evidence = certification_evidence_;
    evidence.evidence_end_time = std::chrono::system_clock::now();
    evidence.evidence_duration_hours = std::chrono::duration<double, std::ratio<3600>>(
        evidence.evidence_end_time - evidence.evidence_start_time).count();

    return evidence;
}

std::string EndToEndSensorPipelineLatency::generateTimingAnalysisReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream report;
    report << "=== END-TO-END SENSOR PIPELINE LATENCY ANALYSIS REPORT ===" << std::endl;
    report << "DO-178C Section 3.2 Compliance Report" << std::endl;
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count()
           << std::endl << std::endl;

    report << "REQUIREMENTS:" << std::endl;
    report << "  End-to-End Latency: < " << config_.max_end_to_end_latency_ms << " ms" << std::endl;
    report << "  Sensor-to-Fusion: < " << config_.max_sensor_to_fusion_ms << " ms" << std::endl;
    report << "  Fusion-to-Output: < " << config_.max_fusion_to_output_ms << " ms" << std::endl;
    report << std::endl;

    report << "OVERALL COMPLIANCE: "
           << (certification_evidence_.meets_latency_requirement ? "PASS" : "FAIL")
           << std::endl << std::endl;

    // Overall statistics
    report << "OVERALL STATISTICS:" << std::endl;
    report << "  Total Samples: " << certification_evidence_.overall_statistics.total_samples
           << std::endl;
    report << "  Mean Latency: " << std::fixed << std::setprecision(2)
           << certification_evidence_.overall_statistics.mean_latency_ms << " ms" << std::endl;
    report << "  Std Deviation: "
           << certification_evidence_.overall_statistics.std_deviation_ms << " ms" << std::endl;
    report << "  Min/Max: "
           << certification_evidence_.overall_statistics.min_latency_ms << " / "
           << certification_evidence_.overall_statistics.max_latency_ms << " ms" << std::endl;
    report << "  95th Percentile: "
           << certification_evidence_.overall_statistics.percentile_95_ms << " ms" << std::endl;
    report << "  99th Percentile: "
           << certification_evidence_.overall_statistics.percentile_99_ms << " ms" << std::endl;
    report << "  Violations: " << certification_evidence_.overall_statistics.violations_count
           << std::endl;
    report << "  Compliance Rate: "
           << certification_evidence_.overall_statistics.compliance_percentage << "%"
           << std::endl << std::endl;

    // Per-sensor breakdown
    report << "PER-SENSOR ANALYSIS:" << std::endl;
    for (const auto& [sensor_type, stats] : certification_evidence_.sensor_statistics) {
        report << "  " << sensor_type << ":" << std::endl;
        report << "    Samples: " << stats.total_samples << std::endl;
        report << "    Mean: " << stats.mean_latency_ms << " ms" << std::endl;
        report << "    Max: " << stats.max_latency_ms << " ms" << std::endl;
        report << "    95%ile: " << stats.percentile_95_ms << " ms" << std::endl;
        report << "    Compliance: " << stats.compliance_percentage << "%" << std::endl;
    }
    report << std::endl;

    // Processing stage breakdown
    report << "AVERAGE STAGE LATENCIES:" << std::endl;
    for (const auto& [stage, latency] : certification_evidence_.average_stage_latencies_ms) {
        report << "  " << std::left << std::setw(25) << stage << ": "
               << std::right << std::setw(8) << std::fixed << std::setprecision(2)
               << latency << " ms" << std::endl;
    }
    report << std::endl;

    // Worst case analysis
    report << "WORST CASE ANALYSIS:" << std::endl;
    report << "  Worst Case Latency: " << certification_evidence_.worst_case_latency_ms
           << " ms" << std::endl;
    report << "  Sensor Type: " << certification_evidence_.worst_case_sensor << std::endl;
    report << "  Timestamp: " << std::chrono::system_clock::to_time_t(
               certification_evidence_.worst_case_timestamp) << std::endl;
    report << std::endl;

    // Recent violations
    if (certification_evidence_.overall_statistics.violations_count > 0) {
        report << "RECENT VIOLATIONS:" << std::endl;
        size_t count = 0;
        for (auto it = cycle_history_.rbegin();
             it != cycle_history_.rend() && count < 10; ++it) {
            if (!it->meets_requirement) {
                report << "  " << it->sensor_type << ": "
                       << it->total_end_to_end_latency_ms << " ms" << std::endl;
                count++;
            }
        }
    }

    return report.str();
}

void EndToEndSensorPipelineLatency::setViolationCallback(
    std::function<void(const SensorCycleLatency&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callback_ = callback;
}

void EndToEndSensorPipelineLatency::setDetailedBreakdownEnabled(bool enable) {
    detailed_breakdown_enabled_ = enable;
}

void EndToEndSensorPipelineLatency::resetStatistics() {
    std::lock_guard<std::mutex> lock(mutex_);

    active_cycles_.clear();
    active_fusion_cycles_.clear();
    cycle_history_.clear();
    fusion_history_.clear();
    sensor_statistics_.clear();

    certification_evidence_ = EndToEndLatencyCertificationEvidence();
    certification_evidence_.evidence_start_time = std::chrono::system_clock::now();
    certification_evidence_.meets_latency_requirement = true;

    AP_LOG_INFO(ap::Subsystem::SENSOR_INTERFACE, "Reset all latency statistics");
}

bool EndToEndSensorPipelineLatency::performSelfTest() {
    AP_LOG_INFO(ap::Subsystem::SENSOR_INTERFACE, "Performing self-test");

    // Test sensor cycle tracking
    uint64_t test_cycle = startSensorCycle("SELF_TEST");

    std::this_thread::sleep_for(std::chrono::microseconds(100));
    markRawSensorReadComplete(test_cycle);

    std::this_thread::sleep_for(std::chrono::microseconds(200));
    markDriverProcessingComplete(test_cycle);

    std::this_thread::sleep_for(std::chrono::microseconds(150));
    markValidationComplete(test_cycle);

    std::this_thread::sleep_for(std::chrono::microseconds(100));
    markFaultDetectionComplete(test_cycle);

    std::this_thread::sleep_for(std::chrono::microseconds(50));
    markFusionInputReady(test_cycle);

    std::this_thread::sleep_for(std::chrono::microseconds(300));
    markFusionProcessingComplete(test_cycle);

    std::this_thread::sleep_for(std::chrono::microseconds(100));
    markOutputAvailable(test_cycle);

    double total_latency = completeSensorCycle(test_cycle);

    // Verify timing is reasonable (accounting for sleep overhead)
    if (total_latency < 0.5 || total_latency > 5.0) {
        AP_LOG_ERROR(ap::Subsystem::SENSOR_INTERFACE, "Self-test failed: unexpected latency " +
                    std::to_string(total_latency) + "ms");
        return false;
    }

    // Test fusion cycle tracking
    uint64_t fusion_test = startFusionCycle();
    markTimeSynchronizationComplete(fusion_test, 0.5);
    markKalmanPredictionComplete(fusion_test, 1.0);
    markMeasurementUpdateComplete(fusion_test, 2.0);
    markStateCorrectionComplete(fusion_test, 0.5);

    double fusion_latency = completeFusionCycle(fusion_test);
    if (std::abs(fusion_latency - 4.0) > 0.1) {
        AP_LOG_ERROR(ap::Subsystem::SENSOR_INTERFACE, "Self-test failed: fusion latency mismatch");
        return false;
    }

    AP_LOG_INFO(ap::Subsystem::SENSOR_INTERFACE, "Self-test passed");
    return true;
}

std::string EndToEndSensorPipelineLatency::exportTimingData(const std::string& format) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream output;

    if (format == "CSV") {
        // CSV header
        output << "cycle_id,sensor_type,total_latency_ms,hw_read_ms,driver_ms,"
               << "validation_ms,fault_detection_ms,fusion_ms,output_ms,meets_req"
               << std::endl;

        // Export recent cycles
        for (const auto& cycle : cycle_history_) {
            output << cycle.cycle_id << ","
                   << cycle.sensor_type << ","
                   << cycle.total_end_to_end_latency_ms << ","
                   << cycle.hardware_read_latency_ms << ","
                   << cycle.driver_processing_latency_ms << ","
                   << cycle.validation_latency_ms << ","
                   << cycle.fault_detection_latency_ms << ","
                   << cycle.fusion_processing_latency_ms << ","
                   << cycle.output_formatting_latency_ms << ","
                   << (cycle.meets_requirement ? "1" : "0")
                   << std::endl;
        }
    } else if (format == "JSON") {
        output << "{" << std::endl;
        output << "  \"cycles\": [" << std::endl;

        bool first = true;
        for (const auto& cycle : cycle_history_) {
            if (!first) output << "," << std::endl;
            output << "    {" << std::endl;
            output << "      \"cycle_id\": " << cycle.cycle_id << "," << std::endl;
            output << "      \"sensor_type\": \"" << cycle.sensor_type << "\"," << std::endl;
            output << "      \"total_latency_ms\": " << cycle.total_end_to_end_latency_ms
                   << "," << std::endl;
            output << "      \"breakdown\": {" << std::endl;
            output << "        \"hardware_read_ms\": " << cycle.hardware_read_latency_ms
                   << "," << std::endl;
            output << "        \"driver_processing_ms\": " << cycle.driver_processing_latency_ms
                   << "," << std::endl;
            output << "        \"validation_ms\": " << cycle.validation_latency_ms
                   << "," << std::endl;
            output << "        \"fault_detection_ms\": " << cycle.fault_detection_latency_ms
                   << "," << std::endl;
            output << "        \"fusion_processing_ms\": " << cycle.fusion_processing_latency_ms
                   << "," << std::endl;
            output << "        \"output_formatting_ms\": " << cycle.output_formatting_latency_ms
                   << std::endl;
            output << "      }," << std::endl;
            output << "      \"meets_requirement\": "
                   << (cycle.meets_requirement ? "true" : "false") << std::endl;
            output << "    }";
            first = false;
        }

        output << std::endl << "  ]" << std::endl;
        output << "}" << std::endl;
    }

    return output.str();
}

// Private methods

void EndToEndSensorPipelineLatency::updateStatistics(const SensorCycleLatency& cycle) {
    // Update sensor-specific statistics
    auto& stats = sensor_statistics_[cycle.sensor_type];

    double latency = cycle.total_end_to_end_latency_ms;
    stats.total_samples++;

    // Update min/max
    stats.min_latency_ms = std::min(stats.min_latency_ms, latency);
    stats.max_latency_ms = std::max(stats.max_latency_ms, latency);

    // Update mean (running average)
    double old_mean = stats.mean_latency_ms;
    stats.mean_latency_ms = old_mean + (latency - old_mean) / stats.total_samples;

    // Update standard deviation
    if (stats.total_samples > 1) {
        double delta = latency - old_mean;
        double delta2 = latency - stats.mean_latency_ms;
        double variance = ((stats.total_samples - 1) * stats.std_deviation_ms *
                          stats.std_deviation_ms + delta * delta2) / stats.total_samples;
        stats.std_deviation_ms = std::sqrt(variance);
    }

    // Update violations
    if (!cycle.meets_requirement) {
        stats.violations_count++;
    }
    stats.compliance_percentage = 100.0 * (stats.total_samples - stats.violations_count) /
                                 stats.total_samples;

    // Update percentiles (simplified - would use proper algorithm for production)
    std::vector<double> recent_latencies;
    for (const auto& c : cycle_history_) {
        if (c.sensor_type == cycle.sensor_type) {
            recent_latencies.push_back(c.total_end_to_end_latency_ms);
        }
    }
    if (!recent_latencies.empty()) {
        std::sort(recent_latencies.begin(), recent_latencies.end());
        stats.percentile_95_ms = calculatePercentile(recent_latencies, 0.95);
        stats.percentile_99_ms = calculatePercentile(recent_latencies, 0.99);
    }

    // Update overall statistics
    certification_evidence_.overall_statistics.total_samples++;

    // Update overall mean
    double old_overall_mean = certification_evidence_.overall_statistics.mean_latency_ms;
    certification_evidence_.overall_statistics.mean_latency_ms =
        old_overall_mean + (latency - old_overall_mean) /
        certification_evidence_.overall_statistics.total_samples;

    // Update overall min/max
    certification_evidence_.overall_statistics.min_latency_ms =
        std::min(certification_evidence_.overall_statistics.min_latency_ms, latency);
    certification_evidence_.overall_statistics.max_latency_ms =
        std::max(certification_evidence_.overall_statistics.max_latency_ms, latency);

    // Update overall violations
    if (!cycle.meets_requirement) {
        certification_evidence_.overall_statistics.violations_count++;
    }
    certification_evidence_.overall_statistics.compliance_percentage =
        100.0 * (certification_evidence_.overall_statistics.total_samples -
                certification_evidence_.overall_statistics.violations_count) /
        certification_evidence_.overall_statistics.total_samples;

    // Update sensor statistics in certification evidence
    certification_evidence_.sensor_statistics[cycle.sensor_type] = stats;
}

void EndToEndSensorPipelineLatency::checkForViolations(const SensorCycleLatency& cycle) {
    if (!cycle.meets_requirement) {
        // Calculate threshold level
        double threshold_percent = (cycle.total_end_to_end_latency_ms /
                                   config_.max_end_to_end_latency_ms) * 100.0;

        std::string level;
        if (threshold_percent >= config_.critical_threshold_percent) {
            level = "CRITICAL";
        } else if (threshold_percent >= config_.error_threshold_percent) {
            level = "ERROR";
        } else if (threshold_percent >= config_.warning_threshold_percent) {
            level = "WARNING";
        }

        AP_LOG_WARNING(ap::Subsystem::SENSOR_INTERFACE,
                      level + " latency violation for " + cycle.sensor_type +
                      ": " + std::to_string(cycle.total_end_to_end_latency_ms) + "ms");

        // Call violation callback
        if (violation_callback_) {
            violation_callback_(cycle);
        }
    }
}

void EndToEndSensorPipelineLatency::updateCertificationEvidence(const SensorCycleLatency& cycle) {
    // Update worst case
    if (cycle.total_end_to_end_latency_ms > certification_evidence_.worst_case_latency_ms) {
        certification_evidence_.worst_case_latency_ms = cycle.total_end_to_end_latency_ms;
        certification_evidence_.worst_case_sensor = cycle.sensor_type;
        certification_evidence_.worst_case_timestamp = std::chrono::system_clock::now();
    }

    // Update compliance status
    if (!cycle.meets_requirement) {
        certification_evidence_.meets_latency_requirement = false;
    }

    // Update average stage latencies
    std::map<std::string, std::pair<double, size_t>> stage_accumulator;

    for (const auto& c : cycle_history_) {
        stage_accumulator["Hardware Read"].first += c.hardware_read_latency_ms;
        stage_accumulator["Hardware Read"].second++;

        stage_accumulator["Driver Processing"].first += c.driver_processing_latency_ms;
        stage_accumulator["Driver Processing"].second++;

        stage_accumulator["Validation"].first += c.validation_latency_ms;
        stage_accumulator["Validation"].second++;

        stage_accumulator["Fault Detection"].first += c.fault_detection_latency_ms;
        stage_accumulator["Fault Detection"].second++;

        stage_accumulator["Fusion Processing"].first += c.fusion_processing_latency_ms;
        stage_accumulator["Fusion Processing"].second++;

        stage_accumulator["Output Formatting"].first += c.output_formatting_latency_ms;
        stage_accumulator["Output Formatting"].second++;
    }

    certification_evidence_.average_stage_latencies_ms.clear();
    for (const auto& [stage, accumulator] : stage_accumulator) {
        if (accumulator.second > 0) {
            certification_evidence_.average_stage_latencies_ms[stage] =
                accumulator.first / accumulator.second;
        }
    }
}

void EndToEndSensorPipelineLatency::analyzeCriticalPath(FusionCycleLatency& fusion_cycle) {
    // Find the sensor input with maximum latency
    double max_latency = 0.0;
    std::string critical_sensor;

    for (const auto& [sensor, latency] : fusion_cycle.sensor_input_latencies_ms) {
        if (latency > max_latency) {
            max_latency = latency;
            critical_sensor = sensor;
        }
    }

    fusion_cycle.critical_path_sensor = critical_sensor;
    fusion_cycle.critical_path_latency_ms = max_latency;
}

double EndToEndSensorPipelineLatency::calculatePercentile(
    const std::vector<double>& sorted_values, double percentile) const {

    if (sorted_values.empty()) return 0.0;

    size_t index = static_cast<size_t>(percentile * (sorted_values.size() - 1));
    return sorted_values[index];
}

std::string EndToEndSensorPipelineLatency::formatLatencyBreakdown(
    const SensorCycleLatency& cycle) const {

    std::stringstream breakdown;
    breakdown << "Sensor: " << cycle.sensor_type << std::endl;
    breakdown << "  Hardware Read: " << std::fixed << std::setprecision(2)
              << cycle.hardware_read_latency_ms << " ms" << std::endl;
    breakdown << "  Driver Processing: " << cycle.driver_processing_latency_ms
              << " ms" << std::endl;
    breakdown << "  Validation: " << cycle.validation_latency_ms << " ms" << std::endl;
    breakdown << "  Fault Detection: " << cycle.fault_detection_latency_ms
              << " ms" << std::endl;
    breakdown << "  Fusion Processing: " << cycle.fusion_processing_latency_ms
              << " ms" << std::endl;
    breakdown << "  Output Formatting: " << cycle.output_formatting_latency_ms
              << " ms" << std::endl;
    breakdown << "  Total End-to-End: " << cycle.total_end_to_end_latency_ms
              << " ms" << std::endl;
    breakdown << "  Meets Requirement: " << (cycle.meets_requirement ? "YES" : "NO")
              << std::endl;

    return breakdown.str();
}

// LatencyTrendMonitor implementation

LatencyTrendMonitor::LatencyTrendMonitor(const EndToEndLatencyConfig& config)
    : config_(config) {
}

void LatencyTrendMonitor::recordLatency(const std::string& sensor_type, double latency_ms) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto& history = latency_history_[sensor_type];
    history.push_back({std::chrono::steady_clock::now(), latency_ms});

    // Limit history size
    if (history.size() > TREND_WINDOW_SIZE) {
        history.pop_front();
    }
}

LatencyTrendMonitor::LatencyTrend LatencyTrendMonitor::analyzeTrend(
    const std::string& sensor_type) const {
    std::lock_guard<std::mutex> lock(mutex_);

    LatencyTrend trend;
    trend.trending_toward_violation = false;
    trend.confidence_level = 0.0;

    auto it = latency_history_.find(sensor_type);
    if (it == latency_history_.end() || it->second.size() < 10) {
        return trend;  // Not enough data
    }

    const auto& history = it->second;

    // Current value
    trend.current_value_ms = history.back().second;

    // Perform linear regression
    double slope, intercept, r_squared;
    performLinearRegression(history, slope, intercept, r_squared);

    trend.trend_slope_ms_per_sample = slope;
    trend.confidence_level = r_squared;

    // Check if trending toward violation
    if (slope > 0 && trend.current_value_ms < config_.max_end_to_end_latency_ms) {
        double samples_to_violation = (config_.max_end_to_end_latency_ms -
                                      trend.current_value_ms) / slope;

        // Assume average time between samples
        if (history.size() >= 2) {
            auto time_span = std::chrono::duration<double>(
                history.back().first - history.front().first).count();
            double avg_sample_interval = time_span / (history.size() - 1);

            trend.estimated_time_to_violation_s = samples_to_violation * avg_sample_interval;
            trend.trending_toward_violation = true;
        }
    }

    return trend;
}

double LatencyTrendMonitor::predictLatency(const std::string& sensor_type,
                                         std::chrono::seconds future_time) const {
    auto trend = analyzeTrend(sensor_type);

    if (trend.confidence_level < 0.5) {
        return trend.current_value_ms;  // Low confidence, return current
    }

    // Simple linear extrapolation
    double future_samples = future_time.count() / 0.1;  // Assume 10Hz sampling
    return trend.current_value_ms + trend.trend_slope_ms_per_sample * future_samples;
}

void LatencyTrendMonitor::performLinearRegression(
    const std::deque<std::pair<std::chrono::steady_clock::time_point, double>>& data,
    double& slope, double& intercept, double& r_squared) const {

    size_t n = data.size();
    if (n < 2) {
        slope = 0;
        intercept = 0;
        r_squared = 0;
        return;
    }

    // Convert time points to relative x values
    std::vector<double> x, y;
    auto start_time = data.front().first;

    for (const auto& [time_point, value] : data) {
        double x_val = std::chrono::duration<double>(time_point - start_time).count();
        x.push_back(x_val);
        y.push_back(value);
    }

    // Calculate sums
    double sum_x = std::accumulate(x.begin(), x.end(), 0.0);
    double sum_y = std::accumulate(y.begin(), y.end(), 0.0);
    double sum_xy = std::inner_product(x.begin(), x.end(), y.begin(), 0.0);
    double sum_x2 = std::inner_product(x.begin(), x.end(), x.begin(), 0.0);
    double sum_y2 = std::inner_product(y.begin(), y.end(), y.begin(), 0.0);

    // Calculate regression coefficients
    double denominator = n * sum_x2 - sum_x * sum_x;
    if (std::abs(denominator) < 1e-10) {
        slope = 0;
        intercept = sum_y / n;
        r_squared = 0;
        return;
    }

    slope = (n * sum_xy - sum_x * sum_y) / denominator;
    intercept = (sum_y - slope * sum_x) / n;

    // Calculate R-squared
    double ss_tot = sum_y2 - sum_y * sum_y / n;
    double ss_res = sum_y2 - intercept * sum_y - slope * sum_xy;

    if (std::abs(ss_tot) < 1e-10) {
        r_squared = 1.0;  // Perfect fit (all y values are the same)
    } else {
        r_squared = 1.0 - (ss_res / ss_tot);
    }
}

} // namespace sensors
} // namespace autopilot