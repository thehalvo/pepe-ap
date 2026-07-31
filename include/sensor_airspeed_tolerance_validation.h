/**
 * @file sensor_airspeed_tolerance_validation.h
 * @brief Formal airspeed error tolerance validation per DO-178C Section 3.2
 * 
 * This module provides formal validation of airspeed sensor accuracy to ensure
 * compliance with the ±3 knots error tolerance requirement. It includes:
 * - Real-time accuracy monitoring
 * - Certification evidence collection
 * - Formal proof generation for DO-178C compliance
 * - Cross-reference validation with redundant sensors
 * 
 * Requirements Traceability:
 * - REQ-SENSOR-3.2.1: Airspeed accuracy shall not exceed ±3 knots error
 * - REQ-SENSOR-3.2.2: Sensor accuracy validation at 40Hz minimum
 * - REQ-SENSOR-3.3.1: DO-178C DAL B compliance for sensor validation
 */

#pragma once

#include <memory>
#include <vector>
#include <deque>
#include <map>
#include <chrono>
#include <mutex>
#include <atomic>
#include <cmath>
#include <string>
#include <optional>
#include <functional>

namespace autopilot {
namespace sensors {

/**
 * @brief Airspeed validation sample for accuracy tracking
 */
struct AirspeedValidationSample {
    double measured_airspeed_knots;      // Measured value from sensor
    double reference_airspeed_knots;     // Reference value (from redundant sensors or model)
    double error_knots;                  // Calculated error (measured - reference)
    double temperature_celsius;          // Temperature at time of measurement
    double pressure_altitude_ft;         // Pressure altitude for context
    std::chrono::steady_clock::time_point timestamp;
    std::string sensor_id;               // Identifier of sensor being validated
    bool within_tolerance;               // True if |error| <= 3.0 knots
};

/**
 * @brief Statistical metrics for airspeed accuracy
 */
struct AirspeedAccuracyMetrics {
    double mean_error_knots{0.0};
    double std_deviation_knots{0.0};
    double max_error_knots{0.0};
    double min_error_knots{0.0};
    double rms_error_knots{0.0};
    double percentile_95_error_knots{0.0};
    size_t total_samples{0};
    size_t out_of_tolerance_count{0};
    double compliance_percentage{100.0};
    std::chrono::steady_clock::time_point last_update;
};

/**
 * @brief Certification evidence for DO-178C compliance
 */
struct AirspeedCertificationEvidence {
    // Compliance tracking
    bool meets_accuracy_requirement{false};
    double worst_case_error_knots{0.0};
    std::chrono::steady_clock::time_point worst_case_timestamp;
    
    // Statistical evidence over certification window
    AirspeedAccuracyMetrics long_term_metrics;
    size_t certification_window_hours{100};  // Hours of data for certification
    
    // Environmental coverage
    double min_temperature_tested_celsius{-55.0};
    double max_temperature_tested_celsius{70.0};
    double min_altitude_tested_ft{0.0};
    double max_altitude_tested_ft{45000.0};
    
    // Formal verification markers
    bool formal_proof_generated{false};
    std::string proof_hash;
    std::chrono::system_clock::time_point proof_timestamp;
};

/**
 * @brief Configuration for airspeed tolerance validation
 */
struct AirspeedToleranceConfig {
    // DO-178C Section 3.2 requirement
    double max_error_tolerance_knots{3.0};
    
    // Validation parameters
    size_t validation_window_samples{1000};
    double validation_rate_hz{40.0};  // Minimum per requirement
    
    // Statistical thresholds
    double max_std_deviation_knots{1.0};  // For consistency
    double max_drift_rate_knots_per_hour{0.5};
    
    // Environmental compensation
    bool enable_temperature_compensation{true};
    bool enable_altitude_compensation{true};
    
    // Certification parameters
    bool collect_certification_evidence{true};
    size_t certification_sample_count{100000};
};

/**
 * @brief Formal airspeed error tolerance validation system
 * 
 * Provides real-time validation of airspeed sensor accuracy against
 * DO-178C requirements with formal proof generation capability.
 */
class AirspeedToleranceValidation {
public:
    AirspeedToleranceValidation(const AirspeedToleranceConfig& config = {});
    ~AirspeedToleranceValidation() = default;
    
    /**
     * @brief Validate airspeed measurement against reference
     * 
     * @param measured_knots Measured airspeed from sensor under test
     * @param reference_knots Reference airspeed (from redundant sensors/model)
     * @param sensor_id Identifier of sensor being validated
     * @param temperature_c Current temperature for compensation
     * @param altitude_ft Current altitude for compensation
     * @return True if within ±3 knots tolerance
     */
    bool validate_measurement(
        double measured_knots,
        double reference_knots,
        const std::string& sensor_id,
        double temperature_c = 15.0,
        double altitude_ft = 0.0
    );
    
    /**
     * @brief Get current accuracy metrics
     */
    AirspeedAccuracyMetrics get_current_metrics() const;
    
    /**
     * @brief Get certification evidence for DO-178C compliance
     */
    AirspeedCertificationEvidence get_certification_evidence() const;
    
    /**
     * @brief Generate formal proof of compliance
     * 
     * Creates mathematical proof that airspeed accuracy meets requirements
     * across all tested conditions.
     */
    std::string generate_formal_proof();
    
    /**
     * @brief Check if sensor currently meets accuracy requirement
     */
    bool is_within_tolerance() const;
    
    /**
     * @brief Get recent validation history
     */
    std::vector<AirspeedValidationSample> get_validation_history(
        size_t max_samples = 100
    ) const;
    
    /**
     * @brief Register callback for out-of-tolerance events
     */
    void register_tolerance_violation_callback(
        std::function<void(const AirspeedValidationSample&)> callback
    );
    
    /**
     * @brief Apply environmental compensation to error measurement
     */
    double apply_environmental_compensation(
        double error_knots,
        double temperature_c,
        double altitude_ft
    ) const;
    
    /**
     * @brief Reset validation statistics
     */
    void reset_statistics();
    
    /**
     * @brief Export certification data for DO-178C documentation
     */
    std::string export_certification_data() const;
    
    /**
     * @brief Self-test validation algorithm
     */
    bool perform_self_test();
    
private:
    AirspeedToleranceConfig config_;
    mutable std::mutex mutex_;
    
    // Validation history
    std::deque<AirspeedValidationSample> validation_history_;
    
    // Current metrics
    AirspeedAccuracyMetrics current_metrics_;
    std::atomic<bool> within_tolerance_{true};
    
    // Certification tracking
    AirspeedCertificationEvidence certification_evidence_;
    std::deque<AirspeedValidationSample> certification_samples_;
    
    // Callbacks
    std::vector<std::function<void(const AirspeedValidationSample&)>> 
        violation_callbacks_;
    
    // Environmental compensation models
    double temperature_compensation_factor(double temperature_c) const;
    double altitude_compensation_factor(double altitude_ft) const;
    
    // Statistical processing
    void update_metrics(const AirspeedValidationSample& sample);
    void update_certification_evidence(const AirspeedValidationSample& sample);
    double calculate_percentile(const std::vector<double>& sorted_errors, 
                               double percentile) const;
    
    // Formal verification
    bool verify_statistical_bounds() const;
    std::string generate_proof_hash(const std::string& proof_content) const;
};

/**
 * @brief Multi-sensor airspeed validation coordinator
 * 
 * Manages validation of multiple airspeed sensors with cross-validation
 * and voting logic for enhanced reliability.
 */
class MultiSensorAirspeedValidator {
public:
    MultiSensorAirspeedValidator(const AirspeedToleranceConfig& config = {});
    
    /**
     * @brief Add sensor to validation pool
     */
    void add_sensor(const std::string& sensor_id);
    
    /**
     * @brief Validate measurement from specific sensor
     */
    bool validate_sensor_measurement(
        const std::string& sensor_id,
        double measured_knots,
        const std::map<std::string, double>& all_measurements,
        double temperature_c = 15.0,
        double altitude_ft = 0.0
    );
    
    /**
     * @brief Get consolidated reference value using voting logic
     */
    std::optional<double> get_reference_airspeed(
        const std::map<std::string, double>& measurements,
        const std::string& exclude_sensor = ""
    ) const;
    
    /**
     * @brief Get per-sensor validation status
     */
    std::map<std::string, bool> get_sensor_status() const;
    
    /**
     * @brief Get per-sensor accuracy metrics
     */
    std::map<std::string, AirspeedAccuracyMetrics> get_all_metrics() const;
    
private:
    std::map<std::string, std::unique_ptr<AirspeedToleranceValidation>> 
        sensor_validators_;
    mutable std::mutex mutex_;
    
    // Voting algorithms
    double median_select(const std::vector<double>& values) const;
    double weighted_average(const std::map<std::string, double>& values,
                           const std::map<std::string, double>& weights) const;
};

} // namespace sensors
} // namespace autopilot