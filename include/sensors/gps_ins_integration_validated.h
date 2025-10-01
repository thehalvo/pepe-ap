/**
 * @file gps_ins_integration_validated.h
 * @brief GPS/INS integration with explicit position error validation and latency tracking
 *
 * This module provides GPS/INS integration that explicitly enforces the <10m
 * horizontal position error requirement and tracks end-to-end sensor pipeline latency
 * per DO-178C Section 3.2 requirements.
 *
 * Key Features:
 * - Formal GPS position error validation with <10m requirement enforcement
 * - End-to-end sensor pipeline latency measurement from raw sensor to fused output
 * - Real-time performance monitoring and certification evidence collection
 * - Automatic degradation handling when requirements are violated
 *
 * Requirements Traceability:
 * - REQ-SENSOR-3.2.3: GPS horizontal position accuracy < ±10m
 * - REQ-SENSOR-3.2.4: End-to-end sensor pipeline latency < 50ms
 * - REQ-SENSOR-3.3.1: Fault detection within 200ms
 */

#pragma once

#include "gps_ins_integration.h"
#include "sensor_gps_position_error_validation.h"
#include "../../sensor_pipeline_latency.h"
#include <memory>
#include <atomic>
#include <functional>

namespace autopilot {
namespace sensors {

/**
 * @brief Configuration for validated GPS/INS integration
 */
struct GPSINSValidatedConfig : public GPSINSConfig {
    // Position error validation
    bool enable_position_validation{true};
    double position_error_threshold_m{10.0};  // DO-178C requirement
    double position_error_warning_m{8.0};     // Warning threshold

    // Latency tracking
    bool enable_latency_tracking{true};
    double latency_warning_ms{40.0};          // 80% of requirement
    double latency_error_ms{50.0};            // DO-178C requirement
    double latency_critical_ms{60.0};         // System degradation

    // Certification evidence collection
    bool collect_certification_data{true};
    size_t certification_sample_count{100000};

    // Performance degradation handling
    bool auto_degrade_on_violation{true};
    double max_position_violations_percent{5.0};
    double max_latency_violations_percent{1.0};
};

/**
 * @brief Performance metrics for validated GPS/INS system
 */
struct GPSINSPerformanceMetrics {
    // Position accuracy metrics
    GPSAccuracyMetrics position_accuracy;
    double current_position_error_m{0.0};
    bool position_within_requirement{true};
    size_t position_violations_count{0};
    double position_compliance_percentage{100.0};

    // Latency metrics
    ap::SensorPipelineLatency::LatencyStatistics latency_stats;
    double current_latency_ms{0.0};
    bool latency_within_requirement{true};
    size_t latency_violations_count{0};
    double latency_compliance_percentage{100.0};

    // Combined metrics
    bool overall_compliance{true};
    std::chrono::steady_clock::time_point last_update;

    // Degradation status
    bool system_degraded{false};
    std::string degradation_reason;
};

/**
 * @brief Validated GPS/INS integration with DO-178C compliance
 *
 * Extends the base GPS/INS integration with explicit position error validation
 * and end-to-end latency tracking to ensure compliance with certification requirements.
 */
class GPSINSIntegrationValidated {
public:
    GPSINSIntegrationValidated(const GPSINSValidatedConfig& config = {});
    ~GPSINSIntegrationValidated();

    /**
     * @brief Initialize the validated integration system
     */
    bool initialize(const Eigen::Vector3d& initial_position_ecef,
                   const Eigen::Vector3d& initial_velocity_ecef,
                   const Eigen::Quaterniond& initial_attitude);

    /**
     * @brief Process IMU data with latency tracking
     *
     * Tracks latency from IMU hardware read through mechanization and fusion
     */
    bool processIMU(const IMUData& imu_data);

    /**
     * @brief Process GPS measurements with position validation
     *
     * Validates GPS position accuracy against <10m requirement and tracks
     * end-to-end latency from GPS measurement to integrated solution
     */
    bool processGPSMeasurements(const std::vector<GPSRawMeasurement>& measurements,
                               const GPSData& gps_solution);

    /**
     * @brief Get navigation solution with validation status
     */
    GPSINSNavigationSolution getNavigationSolution() const;

    /**
     * @brief Check if system meets all DO-178C requirements
     */
    bool meetsRequirements() const;

    /**
     * @brief Get current performance metrics
     */
    GPSINSPerformanceMetrics getPerformanceMetrics() const;

    /**
     * @brief Get GPS position validation evidence
     */
    GPSCertificationEvidence getPositionValidationEvidence() const;

    /**
     * @brief Get sensor pipeline latency report
     */
    std::string getLatencyReport() const;

    /**
     * @brief Generate formal compliance proof
     */
    std::string generateComplianceProof();

    /**
     * @brief Register callback for requirement violations
     */
    void setViolationCallback(
        std::function<void(const std::string& violation_type,
                          const std::string& details)> callback);

    /**
     * @brief Perform system self-test
     */
    bool performSelfTest();

    /**
     * @brief Reset performance metrics
     */
    void resetMetrics();

    /**
     * @brief Export certification data
     */
    std::string exportCertificationData() const;

private:
    class Implementation;
    std::unique_ptr<Implementation> pImpl;
};

/**
 * @brief Real-time performance monitor for GPS/INS integration
 */
class GPSINSPerformanceMonitor {
public:
    GPSINSPerformanceMonitor(const GPSINSValidatedConfig& config);

    /**
     * @brief Start monitoring a processing cycle
     */
    uint64_t startCycle(const std::string& cycle_type);

    /**
     * @brief Complete a processing cycle
     */
    void completeCycle(uint64_t cycle_id);

    /**
     * @brief Record position validation result
     */
    void recordPositionValidation(double error_m, bool within_tolerance);

    /**
     * @brief Check if performance is degrading
     */
    bool isPerformanceDegrading() const;

    /**
     * @brief Get trend analysis
     */
    struct PerformanceTrend {
        double position_error_trend;     // Positive = getting worse
        double latency_trend;            // Positive = getting slower
        double estimated_time_to_violation_s;
        bool trending_to_violation{false};
    };
    PerformanceTrend getPerformanceTrend() const;

private:
    GPSINSValidatedConfig config_;
    std::deque<std::pair<std::chrono::steady_clock::time_point, double>> position_error_history_;
    std::deque<std::pair<std::chrono::steady_clock::time_point, double>> latency_history_;
    std::map<uint64_t, std::chrono::steady_clock::time_point> active_cycles_;
    mutable std::mutex mutex_;

    static constexpr size_t TREND_WINDOW_SIZE = 100;
};

/**
 * @brief Latency breakdown for GPS/INS processing stages
 */
struct GPSINSLatencyBreakdown {
    // IMU processing stages
    double imu_hardware_read_ms{0.0};
    double imu_calibration_ms{0.0};
    double ins_mechanization_ms{0.0};
    double kalman_prediction_ms{0.0};

    // GPS processing stages
    double gps_measurement_validation_ms{0.0};
    double gps_position_validation_ms{0.0};
    double kalman_update_ms{0.0};
    double state_correction_ms{0.0};

    // Total latencies
    double total_imu_latency_ms{0.0};
    double total_gps_latency_ms{0.0};
    double total_end_to_end_ms{0.0};

    // Timestamps
    std::chrono::steady_clock::time_point measurement_start;
    std::chrono::steady_clock::time_point measurement_end;

    bool meets_requirement() const {
        return total_end_to_end_ms < 50.0;  // DO-178C requirement
    }
};

} // namespace sensors
} // namespace autopilot