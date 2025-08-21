/**
 * @file sensor_spurious_data_detection.h
 * @brief Real-time spurious sensor data detection with 200ms guarantee per DO-178C
 * 
 * This module provides guaranteed detection and flagging of invalid or spurious
 * sensor data within 200ms as required by DO-178C Section 3.1. It includes:
 * - Real-time anomaly detection algorithms
 * - Deterministic timing guarantees with WCET analysis
 * - Multi-sensor cross-validation
 * - Spike, freeze, drift, and noise detection
 * - Certification evidence collection
 * 
 * Requirements Traceability:
 * - REQ-SENSOR-3.1.1: Invalid/spurious data flagged within 200ms
 * - REQ-SENSOR-3.1.2: Real-time sensor validation at 40Hz minimum
 * - REQ-SENSOR-3.3.3: DO-178C DAL B compliance for safety-critical detection
 */

#pragma once

#include <memory>
#include <vector>
#include <deque>
#include <array>
#include <chrono>
#include <mutex>
#include <atomic>
#include <string>
#include <map>
#include <functional>
#include <optional>

namespace autopilot {
namespace sensors {

/**
 * @brief Types of spurious data anomalies
 */
enum class SpuriousDataType {
    NONE = 0,
    SPIKE = 1,              // Sudden large change
    FREEZE = 2,             // Value stuck/frozen
    DRIFT = 3,              // Gradual deviation from expected
    NOISE_EXCESSIVE = 4,    // High-frequency noise above threshold
    OUT_OF_RANGE = 5,       // Value outside physical limits
    RATE_EXCEEDED = 6,      // Rate of change too high
    CROSS_CHECK_FAIL = 7,   // Failed cross-sensor validation
    PATTERN_ANOMALY = 8     // Unusual pattern detected
};

/**
 * @brief Detection event with timing information
 */
struct SpuriousDataEvent {
    SpuriousDataType type;
    double sensor_value;
    double expected_value;
    double deviation;
    std::string sensor_id;
    std::string sensor_type;  // airspeed, altitude, attitude, etc.
    
    // Timing guarantees
    std::chrono::steady_clock::time_point data_timestamp;
    std::chrono::steady_clock::time_point detection_timestamp;
    std::chrono::microseconds detection_latency_us;
    
    // Context
    bool safety_critical;
    std::string detection_algorithm;
    double confidence_score;  // 0.0 to 1.0
};

/**
 * @brief Real-time detection statistics
 */
struct DetectionStatistics {
    // Timing performance
    std::chrono::microseconds min_latency_us{std::chrono::microseconds::max()};
    std::chrono::microseconds max_latency_us{0};
    std::chrono::microseconds mean_latency_us{0};
    std::chrono::microseconds percentile_99_latency_us{0};
    
    // Detection counts by type
    std::map<SpuriousDataType, size_t> detections_by_type;
    size_t total_detections{0};
    size_t false_positives{0};
    size_t missed_detections{0};  // Known from test injection
    
    // Compliance tracking
    size_t samples_within_200ms{0};
    size_t samples_exceeding_200ms{0};
    double compliance_percentage{100.0};
    
    // Processing performance
    double cpu_usage_percent{0.0};
    size_t samples_processed{0};
    std::chrono::steady_clock::time_point last_update;
};

/**
 * @brief Certification evidence for DO-178C compliance
 */
struct SpuriousDetectionCertification {
    // Timing guarantee compliance
    bool meets_200ms_requirement{false};
    std::chrono::microseconds worst_case_latency_us{0};
    std::chrono::steady_clock::time_point worst_case_timestamp;
    
    // Detection effectiveness
    double detection_rate_percent{0.0};
    double false_positive_rate_percent{0.0};
    std::map<SpuriousDataType, double> detection_rate_by_type;
    
    // Test coverage
    size_t test_patterns_injected{0};
    size_t test_patterns_detected{0};
    bool all_anomaly_types_tested{false};
    
    // Formal verification
    bool wcet_analysis_complete{false};
    std::chrono::microseconds wcet_bound_us{0};
    std::string wcet_proof_hash;
    
    // Long-term statistics
    DetectionStatistics long_term_stats;
    size_t certification_hours{100};
};

/**
 * @brief Configuration for spurious data detection
 */
struct SpuriousDetectionConfig {
    // DO-178C requirement
    std::chrono::milliseconds max_detection_time_ms{200};
    
    // Detection thresholds
    double spike_threshold_sigma{5.0};      // Standard deviations
    double freeze_time_threshold_ms{500.0}; // Time with no change
    double drift_rate_threshold{0.1};       // Per second
    double noise_threshold_rms{0.05};       // RMS noise level
    
    // Processing parameters
    size_t history_window_size{100};
    double detection_rate_hz{50.0};         // > 40Hz requirement
    
    // Algorithm selection
    bool enable_kalman_residual{true};
    bool enable_statistical_detection{true};
    bool enable_pattern_recognition{true};
    bool enable_cross_validation{true};
    
    // Certification mode
    bool collect_certification_data{true};
    bool inject_test_patterns{false};
};

/**
 * @brief Real-time spurious sensor data detector
 * 
 * Provides deterministic detection of invalid sensor data within
 * 200ms guarantee for DO-178C compliance.
 */
class SpuriousDataDetector {
public:
    SpuriousDataDetector(const SpuriousDetectionConfig& config = {});
    ~SpuriousDataDetector() = default;
    
    /**
     * @brief Process sensor sample for spurious data detection
     * 
     * @param sensor_id Unique sensor identifier
     * @param sensor_type Type of sensor (airspeed, altitude, etc.)
     * @param value Current sensor value
     * @param timestamp Sensor data timestamp
     * @param expected_value Optional expected value from model/filter
     * @return Detection result if anomaly found
     */
    std::optional<SpuriousDataEvent> process_sample(
        const std::string& sensor_id,
        const std::string& sensor_type,
        double value,
        std::chrono::steady_clock::time_point timestamp,
        std::optional<double> expected_value = std::nullopt
    );
    
    /**
     * @brief Batch process multiple sensor samples
     * 
     * Optimized for processing multiple sensors in parallel
     */
    std::vector<SpuriousDataEvent> process_batch(
        const std::map<std::string, double>& sensor_values,
        std::chrono::steady_clock::time_point timestamp
    );
    
    /**
     * @brief Get current detection statistics
     */
    DetectionStatistics get_statistics() const;
    
    /**
     * @brief Get certification evidence
     */
    SpuriousDetectionCertification get_certification_evidence() const;
    
    /**
     * @brief Register callback for spurious data events
     */
    void register_event_callback(
        std::function<void(const SpuriousDataEvent&)> callback
    );
    
    /**
     * @brief Inject test pattern for certification
     */
    void inject_test_anomaly(
        const std::string& sensor_id,
        SpuriousDataType type,
        double magnitude
    );
    
    /**
     * @brief Perform WCET (Worst-Case Execution Time) analysis
     */
    std::chrono::microseconds analyze_wcet();
    
    /**
     * @brief Generate formal proof of timing compliance
     */
    std::string generate_timing_proof();
    
    /**
     * @brief Reset detection statistics
     */
    void reset_statistics();
    
    /**
     * @brief Self-test detection algorithms
     */
    bool perform_self_test();
    
private:
    SpuriousDetectionConfig config_;
    mutable std::mutex mutex_;
    
    // Per-sensor state
    struct SensorState {
        std::deque<double> value_history;
        std::deque<std::chrono::steady_clock::time_point> time_history;
        double last_value{0.0};
        std::chrono::steady_clock::time_point last_update;
        
        // Statistical tracking
        double mean{0.0};
        double std_dev{1.0};
        double min_value{0.0};
        double max_value{0.0};
        
        // Detection state
        bool frozen{false};
        std::chrono::steady_clock::time_point freeze_start;
        
        // Kalman filter state (simplified)
        double kalman_estimate{0.0};
        double kalman_variance{1.0};
    };
    
    std::map<std::string, SensorState> sensor_states_;
    
    // Detection statistics
    DetectionStatistics statistics_;
    SpuriousDetectionCertification certification_;
    
    // Event callbacks
    std::vector<std::function<void(const SpuriousDataEvent&)>> callbacks_;
    
    // Test injection
    struct TestInjection {
        SpuriousDataType type;
        double magnitude;
        std::chrono::steady_clock::time_point inject_time;
    };
    std::map<std::string, TestInjection> test_injections_;
    
    // Detection algorithms
    std::optional<SpuriousDataEvent> detect_spike(
        const std::string& sensor_id,
        double value,
        const SensorState& state,
        std::chrono::steady_clock::time_point timestamp
    );
    
    std::optional<SpuriousDataEvent> detect_freeze(
        const std::string& sensor_id,
        double value,
        SensorState& state,
        std::chrono::steady_clock::time_point timestamp
    );
    
    std::optional<SpuriousDataEvent> detect_drift(
        const std::string& sensor_id,
        double value,
        const SensorState& state,
        std::chrono::steady_clock::time_point timestamp
    );
    
    std::optional<SpuriousDataEvent> detect_noise(
        const std::string& sensor_id,
        const SensorState& state,
        std::chrono::steady_clock::time_point timestamp
    );
    
    std::optional<SpuriousDataEvent> detect_range_violation(
        const std::string& sensor_id,
        const std::string& sensor_type,
        double value,
        std::chrono::steady_clock::time_point timestamp
    );
    
    std::optional<SpuriousDataEvent> detect_rate_violation(
        const std::string& sensor_id,
        double value,
        const SensorState& state,
        std::chrono::steady_clock::time_point timestamp
    );
    
    // Kalman residual check
    std::optional<SpuriousDataEvent> check_kalman_residual(
        const std::string& sensor_id,
        double value,
        SensorState& state,
        std::chrono::steady_clock::time_point timestamp
    );
    
    // Helper functions
    void update_sensor_state(
        SensorState& state,
        double value,
        std::chrono::steady_clock::time_point timestamp
    );
    
    void update_statistics(
        const SpuriousDataEvent& event
    );
    
    void update_certification(
        const SpuriousDataEvent& event
    );
    
    double calculate_rms_noise(const std::deque<double>& values) const;
    
    std::pair<double, double> get_sensor_limits(
        const std::string& sensor_type
    ) const;
    
    double get_max_rate_limit(const std::string& sensor_type) const;
    
    // Timing analysis
    std::chrono::microseconds measure_algorithm_time(
        std::function<void()> algorithm
    ) const;
};

/**
 * @brief Multi-sensor spurious data correlator
 * 
 * Performs cross-sensor validation to detect correlated failures
 * and improve spurious data detection accuracy.
 */
class MultiSensorCorrelator {
public:
    MultiSensorCorrelator(const SpuriousDetectionConfig& config = {});
    
    /**
     * @brief Add sensor to correlation group
     */
    void add_sensor(
        const std::string& sensor_id,
        const std::string& sensor_type,
        const std::string& correlation_group
    );
    
    /**
     * @brief Process correlated sensor data
     */
    std::vector<SpuriousDataEvent> process_correlated_data(
        const std::map<std::string, double>& sensor_values,
        std::chrono::steady_clock::time_point timestamp
    );
    
    /**
     * @brief Define correlation rules between sensors
     */
    void add_correlation_rule(
        const std::string& sensor1_type,
        const std::string& sensor2_type,
        std::function<bool(double, double)> validation_func
    );
    
    /**
     * @brief Get correlation matrix between sensors
     */
    std::map<std::pair<std::string, std::string>, double> 
    get_correlation_matrix() const;
    
private:
    struct SensorInfo {
        std::string sensor_type;
        std::string correlation_group;
        std::unique_ptr<SpuriousDataDetector> detector;
    };
    
    std::map<std::string, SensorInfo> sensors_;
    
    // Correlation rules
    std::map<std::pair<std::string, std::string>, 
             std::function<bool(double, double)>> correlation_rules_;
    
    // Correlation tracking
    std::map<std::pair<std::string, std::string>, double> correlation_scores_;
    
    mutable std::mutex mutex_;
    
    // Cross-validation methods
    bool validate_airspeed_altitude_correlation(
        double airspeed,
        double altitude,
        double vertical_speed
    ) const;
    
    bool validate_attitude_rate_correlation(
        double pitch,
        double pitch_rate,
        double dt
    ) const;
    
    bool validate_gps_inertial_correlation(
        double gps_velocity,
        double inertial_velocity
    ) const;
};

/**
 * @brief Real-time performance monitor for detection system
 */
class DetectionPerformanceMonitor {
public:
    DetectionPerformanceMonitor();
    
    /**
     * @brief Record detection event timing
     */
    void record_detection_timing(
        std::chrono::microseconds latency,
        bool within_requirement
    );
    
    /**
     * @brief Get timing compliance report
     */
    struct TimingReport {
        double compliance_percentage;
        std::chrono::microseconds p50_latency;
        std::chrono::microseconds p95_latency;
        std::chrono::microseconds p99_latency;
        std::chrono::microseconds max_latency;
        size_t total_samples;
        size_t violations;
    };
    
    TimingReport get_timing_report() const;
    
    /**
     * @brief Check if system meets timing requirements
     */
    bool is_compliant() const;
    
private:
    mutable std::mutex mutex_;
    std::vector<std::chrono::microseconds> latency_samples_;
    size_t violations_{0};
    std::atomic<bool> compliant_{true};
};

} // namespace sensors
} // namespace autopilot