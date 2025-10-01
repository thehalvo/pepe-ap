/**
 * @file sensor_pipeline_end_to_end_latency.h
 * @brief Formal end-to-end sensor pipeline latency measurement from raw sensor to fused output
 *
 * This module provides comprehensive latency tracking across the entire sensor
 * processing pipeline, ensuring compliance with DO-178C Section 3.2 requirements:
 * - End-to-end sensor pipeline latency must be < 50ms in normal operation
 * - Formal measurement from raw sensor reading to fused output availability
 *
 * Key Features:
 * - Tracks latency across all sensor types (GPS, INS, Air Data, etc.)
 * - Measures individual processing stages and identifies bottlenecks
 * - Provides real-time alerts and certification evidence
 * - Supports multi-sensor fusion latency analysis
 *
 * Requirements Traceability:
 * - REQ-SENSOR-3.2.4: End-to-end sensor pipeline latency < 50ms
 * - REQ-FCC-1.2.1: Total loop delay from sensor to actuator < 40ms
 * - REQ-SENSOR-3.3.1: Fault detection within 100ms
 */

#pragma once

#include "sensor_pipeline_latency.h"
#include "sensor_interface.h"
#include "data_fusion.h"
#include <chrono>
#include <memory>
#include <vector>
#include <map>
#include <deque>
#include <atomic>
#include <thread>

namespace autopilot {
namespace sensors {

/**
 * @brief End-to-end latency measurement configuration
 */
struct EndToEndLatencyConfig {
    // DO-178C Requirements
    double max_end_to_end_latency_ms{50.0};      // Section 3.2 requirement
    double max_sensor_to_fusion_ms{30.0};        // Sensor to fusion budget
    double max_fusion_to_output_ms{20.0};        // Fusion to output budget

    // Alert thresholds
    double warning_threshold_percent{80.0};       // % of requirement for warning
    double error_threshold_percent{100.0};        // % of requirement for error
    double critical_threshold_percent{120.0};     // % for system degradation

    // Measurement configuration
    bool enable_detailed_breakdown{true};         // Track all stages
    bool enable_statistical_analysis{true};       // Compute statistics
    size_t measurement_history_size{10000};       // History for analysis

    // Certification configuration
    bool collect_certification_evidence{true};
    bool generate_timing_diagrams{true};
    size_t certification_sample_count{100000};
};

/**
 * @brief Latency measurement for a complete sensor processing cycle
 */
struct SensorCycleLatency {
    // Unique cycle identifier
    uint64_t cycle_id;
    std::string sensor_type;  // GPS, INS, AirData, etc.

    // Timing stages
    std::chrono::steady_clock::time_point raw_sensor_read_start;
    std::chrono::steady_clock::time_point raw_sensor_read_complete;
    std::chrono::steady_clock::time_point driver_processing_complete;
    std::chrono::steady_clock::time_point validation_complete;
    std::chrono::steady_clock::time_point fault_detection_complete;
    std::chrono::steady_clock::time_point fusion_input_ready;
    std::chrono::steady_clock::time_point fusion_processing_complete;
    std::chrono::steady_clock::time_point output_available;

    // Calculated latencies (milliseconds)
    double hardware_read_latency_ms{0.0};
    double driver_processing_latency_ms{0.0};
    double validation_latency_ms{0.0};
    double fault_detection_latency_ms{0.0};
    double pre_fusion_latency_ms{0.0};
    double fusion_processing_latency_ms{0.0};
    double output_formatting_latency_ms{0.0};
    double total_end_to_end_latency_ms{0.0};

    // Quality indicators
    bool meets_requirement{true};
    bool data_valid{true};
    uint32_t sample_count{0};  // Number of sensor samples in this cycle
};

/**
 * @brief Multi-sensor fusion latency tracking
 */
struct FusionCycleLatency {
    uint64_t fusion_cycle_id;
    std::chrono::steady_clock::time_point cycle_start;
    std::chrono::steady_clock::time_point cycle_end;

    // Input sensor latencies
    std::map<std::string, double> sensor_input_latencies_ms;

    // Fusion stages
    double time_synchronization_ms{0.0};
    double kalman_prediction_ms{0.0};
    double measurement_update_ms{0.0};
    double state_correction_ms{0.0};
    double output_generation_ms{0.0};

    // Total fusion latency
    double total_fusion_latency_ms{0.0};

    // Critical path analysis
    std::string critical_path_sensor;
    double critical_path_latency_ms{0.0};
};

/**
 * @brief Certification evidence for end-to-end latency
 */
struct EndToEndLatencyCertificationEvidence {
    // Compliance tracking
    bool meets_latency_requirement{true};
    double worst_case_latency_ms{0.0};
    std::chrono::system_clock::time_point worst_case_timestamp;
    std::string worst_case_sensor;

    // Statistical evidence
    struct LatencyStatistics {
        double mean_latency_ms{0.0};
        double std_deviation_ms{0.0};
        double min_latency_ms{999999.0};
        double max_latency_ms{0.0};
        double percentile_95_ms{0.0};
        double percentile_99_ms{0.0};
        uint64_t total_samples{0};
        uint64_t violations_count{0};
        double compliance_percentage{100.0};
    };

    // Per-sensor statistics
    std::map<std::string, LatencyStatistics> sensor_statistics;

    // Overall statistics
    LatencyStatistics overall_statistics;

    // Processing stage breakdown
    std::map<std::string, double> average_stage_latencies_ms;

    // Certification timestamps
    std::chrono::system_clock::time_point evidence_start_time;
    std::chrono::system_clock::time_point evidence_end_time;
    double evidence_duration_hours{0.0};
};

/**
 * @brief End-to-end sensor pipeline latency measurement system
 */
class EndToEndSensorPipelineLatency {
public:
    EndToEndSensorPipelineLatency(const EndToEndLatencyConfig& config = {});
    ~EndToEndSensorPipelineLatency();

    /**
     * @brief Start tracking a new sensor processing cycle
     * @param sensor_type Type of sensor (GPS, INS, etc.)
     * @return Unique cycle ID for tracking
     */
    uint64_t startSensorCycle(const std::string& sensor_type);

    /**
     * @brief Mark completion of a processing stage
     */
    void markRawSensorReadComplete(uint64_t cycle_id);
    void markDriverProcessingComplete(uint64_t cycle_id);
    void markValidationComplete(uint64_t cycle_id);
    void markFaultDetectionComplete(uint64_t cycle_id);
    void markFusionInputReady(uint64_t cycle_id);
    void markFusionProcessingComplete(uint64_t cycle_id);
    void markOutputAvailable(uint64_t cycle_id);

    /**
     * @brief Complete a sensor cycle and calculate latencies
     * @return Total end-to-end latency in milliseconds
     */
    double completeSensorCycle(uint64_t cycle_id);

    /**
     * @brief Start tracking a fusion cycle
     * @return Fusion cycle ID
     */
    uint64_t startFusionCycle();

    /**
     * @brief Track fusion processing stages
     */
    void markTimeSynchronizationComplete(uint64_t fusion_cycle_id, double latency_ms);
    void markKalmanPredictionComplete(uint64_t fusion_cycle_id, double latency_ms);
    void markMeasurementUpdateComplete(uint64_t fusion_cycle_id, double latency_ms);
    void markStateCorrectionComplete(uint64_t fusion_cycle_id, double latency_ms);

    /**
     * @brief Complete fusion cycle
     */
    double completeFusionCycle(uint64_t fusion_cycle_id);

    /**
     * @brief Get current latency statistics
     */
    EndToEndLatencyCertificationEvidence::LatencyStatistics getLatencyStatistics(
        const std::string& sensor_type = "") const;

    /**
     * @brief Get detailed cycle information
     */
    std::vector<SensorCycleLatency> getRecentCycles(
        size_t count = 100, const std::string& sensor_type = "") const;

    /**
     * @brief Check if system meets timing requirements
     */
    bool meetsTimingRequirements() const;

    /**
     * @brief Get worst-case execution time analysis
     */
    std::map<std::string, double> getWorstCaseAnalysis() const;

    /**
     * @brief Generate certification evidence
     */
    EndToEndLatencyCertificationEvidence getCertificationEvidence() const;

    /**
     * @brief Generate formal timing analysis report
     */
    std::string generateTimingAnalysisReport() const;

    /**
     * @brief Set callback for latency violations
     */
    void setViolationCallback(
        std::function<void(const SensorCycleLatency&)> callback);

    /**
     * @brief Enable/disable detailed timing breakdown
     */
    void setDetailedBreakdownEnabled(bool enable);

    /**
     * @brief Reset all statistics
     */
    void resetStatistics();

    /**
     * @brief Perform latency measurement self-test
     */
    bool performSelfTest();

    /**
     * @brief Export timing data for analysis
     */
    std::string exportTimingData(const std::string& format = "CSV") const;

private:
    EndToEndLatencyConfig config_;

    // Active cycles being tracked
    std::map<uint64_t, SensorCycleLatency> active_cycles_;
    std::map<uint64_t, FusionCycleLatency> active_fusion_cycles_;

    // Completed cycle history
    std::deque<SensorCycleLatency> cycle_history_;
    std::deque<FusionCycleLatency> fusion_history_;

    // Statistics
    std::map<std::string, EndToEndLatencyCertificationEvidence::LatencyStatistics>
        sensor_statistics_;
    EndToEndLatencyCertificationEvidence certification_evidence_;

    // Callbacks
    std::function<void(const SensorCycleLatency&)> violation_callback_;

    // State
    std::atomic<uint64_t> next_cycle_id_{1};
    std::atomic<uint64_t> next_fusion_cycle_id_{1};
    std::atomic<bool> detailed_breakdown_enabled_{true};

    // Thread safety
    mutable std::mutex mutex_;

    // Timing analysis
    void updateStatistics(const SensorCycleLatency& cycle);
    void checkForViolations(const SensorCycleLatency& cycle);
    void updateCertificationEvidence(const SensorCycleLatency& cycle);
    void analyzeCriticalPath(FusionCycleLatency& fusion_cycle);

    // Helpers
    double calculatePercentile(const std::vector<double>& sorted_values, double percentile) const;
    std::string formatLatencyBreakdown(const SensorCycleLatency& cycle) const;
};

/**
 * @brief RAII helper for automatic cycle tracking
 */
class ScopedSensorCycleTracker {
public:
    ScopedSensorCycleTracker(EndToEndSensorPipelineLatency& tracker,
                           const std::string& sensor_type)
        : tracker_(tracker), completed_(false) {
        cycle_id_ = tracker_.startSensorCycle(sensor_type);
    }

    ~ScopedSensorCycleTracker() {
        if (!completed_) {
            tracker_.completeSensorCycle(cycle_id_);
        }
    }

    uint64_t getCycleId() const { return cycle_id_; }

    void markRawSensorReadComplete() {
        tracker_.markRawSensorReadComplete(cycle_id_);
    }

    void markDriverProcessingComplete() {
        tracker_.markDriverProcessingComplete(cycle_id_);
    }

    void markValidationComplete() {
        tracker_.markValidationComplete(cycle_id_);
    }

    void markFaultDetectionComplete() {
        tracker_.markFaultDetectionComplete(cycle_id_);
    }

    void markFusionInputReady() {
        tracker_.markFusionInputReady(cycle_id_);
    }

    void markFusionProcessingComplete() {
        tracker_.markFusionProcessingComplete(cycle_id_);
    }

    void markOutputAvailable() {
        tracker_.markOutputAvailable(cycle_id_);
        completed_ = true;
    }

    double complete() {
        completed_ = true;
        return tracker_.completeSensorCycle(cycle_id_);
    }

private:
    EndToEndSensorPipelineLatency& tracker_;
    uint64_t cycle_id_;
    bool completed_;
};

/**
 * @brief Real-time latency monitor with trend analysis
 */
class LatencyTrendMonitor {
public:
    LatencyTrendMonitor(const EndToEndLatencyConfig& config);

    /**
     * @brief Record a latency measurement
     */
    void recordLatency(const std::string& sensor_type, double latency_ms);

    /**
     * @brief Analyze trend for potential violations
     */
    struct LatencyTrend {
        double current_value_ms;
        double trend_slope_ms_per_sample;
        double estimated_time_to_violation_s;
        bool trending_toward_violation;
        double confidence_level;  // 0-1
    };

    LatencyTrend analyzeTrend(const std::string& sensor_type) const;

    /**
     * @brief Predict future latency
     */
    double predictLatency(const std::string& sensor_type,
                         std::chrono::seconds future_time) const;

private:
    EndToEndLatencyConfig config_;
    std::map<std::string, std::deque<std::pair<
        std::chrono::steady_clock::time_point, double>>> latency_history_;
    mutable std::mutex mutex_;

    static constexpr size_t TREND_WINDOW_SIZE = 100;

    void performLinearRegression(
        const std::deque<std::pair<std::chrono::steady_clock::time_point, double>>& data,
        double& slope, double& intercept, double& r_squared) const;
};

} // namespace sensors
} // namespace autopilot