/**
 * @file sensor_gps_position_error_validation.h
 * @brief Formal GPS horizontal position error validation per DO-178C Section 3.2
 * 
 * This module provides formal validation of GPS position accuracy to ensure
 * compliance with the ±10m horizontal position error requirement. It includes:
 * - Real-time horizontal position accuracy monitoring
 * - Multi-constellation GPS validation (GPS, GLONASS, Galileo, BeiDou)
 * - Certification evidence collection with formal proof generation
 * - RAIM (Receiver Autonomous Integrity Monitoring) integration
 * - Differential GPS accuracy enhancement tracking
 * 
 * Requirements Traceability:
 * - REQ-SENSOR-3.2.3: GPS horizontal position accuracy < ±10m
 * - REQ-SENSOR-3.2.4: GPS/INS integration accuracy validation
 * - REQ-SENSOR-3.3.2: DO-178C DAL B compliance for GPS validation
 */

#pragma once

#include <memory>
#include <vector>
#include <deque>
#include <chrono>
#include <mutex>
#include <atomic>
#include <cmath>
#include <string>
#include <map>
#include <optional>
#include <functional>

namespace autopilot {
namespace sensors {

/**
 * @brief GPS position validation sample for accuracy tracking
 */
struct GPSPositionValidationSample {
    // Position data
    double measured_latitude_deg;
    double measured_longitude_deg;
    double measured_altitude_m;
    
    // Reference position (from high-accuracy source or averaged solution)
    double reference_latitude_deg;
    double reference_longitude_deg;
    double reference_altitude_m;
    
    // Calculated errors
    double horizontal_error_m;      // 2D horizontal position error
    double vertical_error_m;        // Vertical error (not part of requirement)
    double north_error_m;           // North component of error
    double east_error_m;            // East component of error
    
    // GPS quality indicators
    size_t satellites_used;
    double hdop;                    // Horizontal Dilution of Precision
    double pdop;                    // Position Dilution of Precision
    std::string constellation;      // GPS, GLONASS, Galileo, BeiDou, Multi
    
    // Environmental data
    double signal_to_noise_ratio_db;
    bool differential_correction_applied;
    double ionospheric_delay_m;
    double tropospheric_delay_m;
    
    // Metadata
    std::chrono::steady_clock::time_point timestamp;
    std::string receiver_id;
    bool within_tolerance;          // True if horizontal_error <= 10.0m
};

/**
 * @brief Statistical metrics for GPS position accuracy
 */
struct GPSAccuracyMetrics {
    // Horizontal accuracy statistics
    double mean_horizontal_error_m{0.0};
    double std_deviation_horizontal_m{0.0};
    double max_horizontal_error_m{0.0};
    double min_horizontal_error_m{0.0};
    double rms_horizontal_error_m{0.0};
    double cep_50_m{0.0};           // Circular Error Probable (50%)
    double cep_95_m{0.0};           // Circular Error Probable (95%)
    double percentile_95_horizontal_m{0.0};
    
    // Component statistics
    double mean_north_error_m{0.0};
    double mean_east_error_m{0.0};
    double std_north_error_m{0.0};
    double std_east_error_m{0.0};
    
    // Sample counts
    size_t total_samples{0};
    size_t out_of_tolerance_count{0};
    double compliance_percentage{100.0};
    
    // Constellation breakdown
    std::map<std::string, size_t> samples_per_constellation;
    std::map<std::string, double> mean_error_per_constellation;
    
    std::chrono::steady_clock::time_point last_update;
};

/**
 * @brief GPS certification evidence for DO-178C compliance
 */
struct GPSCertificationEvidence {
    // Compliance tracking
    bool meets_accuracy_requirement{false};
    double worst_case_horizontal_error_m{0.0};
    std::chrono::steady_clock::time_point worst_case_timestamp;
    double worst_case_latitude_deg{0.0};
    double worst_case_longitude_deg{0.0};
    
    // Statistical evidence
    GPSAccuracyMetrics long_term_metrics;
    size_t certification_window_hours{100};
    
    // Environmental coverage
    size_t min_satellites_tested{4};
    size_t max_satellites_tested{32};
    double min_hdop_tested{10.0};
    double max_hdop_tested{0.5};
    
    // Constellation coverage
    bool gps_tested{false};
    bool glonass_tested{false};
    bool galileo_tested{false};
    bool beidou_tested{false};
    bool multi_constellation_tested{false};
    
    // Formal verification
    bool formal_proof_generated{false};
    std::string proof_hash;
    std::chrono::system_clock::time_point proof_timestamp;
    
    // RAIM validation
    size_t raim_available_samples{0};
    size_t raim_unavailable_samples{0};
    double raim_availability_percentage{0.0};
};

/**
 * @brief Configuration for GPS position error validation
 */
struct GPSPositionValidationConfig {
    // DO-178C Section 3.2 requirement
    double max_horizontal_error_tolerance_m{10.0};
    
    // Validation parameters
    size_t validation_window_samples{1000};
    double validation_rate_hz{10.0};  // Typical GPS update rate
    
    // Statistical thresholds
    double max_cep_95_m{8.0};         // 95% must be within 8m for margin
    double max_std_deviation_m{3.0};   // For consistency
    
    // Quality filters
    double min_satellites_required{4};
    double max_hdop_allowed{5.0};
    double min_snr_db{30.0};
    
    // Certification parameters
    bool collect_certification_evidence{true};
    size_t certification_sample_count{100000};
    
    // Differential GPS settings
    bool prefer_differential_gps{true};
    double differential_timeout_seconds{30.0};
};

/**
 * @brief Formal GPS horizontal position error validation system
 * 
 * Provides real-time validation of GPS position accuracy against
 * DO-178C requirements with formal proof generation capability.
 */
class GPSPositionErrorValidation {
public:
    GPSPositionErrorValidation(const GPSPositionValidationConfig& config = {});
    ~GPSPositionErrorValidation() = default;
    
    /**
     * @brief Validate GPS position measurement against reference
     * 
     * @param measured_lat_deg Measured latitude from GPS receiver
     * @param measured_lon_deg Measured longitude from GPS receiver
     * @param measured_alt_m Measured altitude (optional)
     * @param reference_lat_deg Reference latitude (high-accuracy or averaged)
     * @param reference_lon_deg Reference longitude
     * @param reference_alt_m Reference altitude
     * @param receiver_id Identifier of GPS receiver
     * @param quality GPS quality parameters
     * @return True if horizontal error within ±10m tolerance
     */
    struct GPSQualityParams {
        size_t satellites_used{8};
        double hdop{1.5};
        double pdop{2.5};
        std::string constellation{"GPS"};
        double snr_db{35.0};
        bool differential_correction{false};
        double ionospheric_delay_m{0.0};
        double tropospheric_delay_m{0.0};
    };
    
    bool validate_position(
        double measured_lat_deg,
        double measured_lon_deg,
        double measured_alt_m,
        double reference_lat_deg,
        double reference_lon_deg,
        double reference_alt_m,
        const std::string& receiver_id,
        const GPSQualityParams& quality = {}
    );
    
    /**
     * @brief Calculate horizontal distance between two WGS84 positions
     * 
     * Uses Vincenty's formulae for accurate distance calculation
     */
    static double calculate_horizontal_distance_m(
        double lat1_deg, double lon1_deg,
        double lat2_deg, double lon2_deg
    );
    
    /**
     * @brief Get current accuracy metrics
     */
    GPSAccuracyMetrics get_current_metrics() const;
    
    /**
     * @brief Get certification evidence for DO-178C compliance
     */
    GPSCertificationEvidence get_certification_evidence() const;
    
    /**
     * @brief Generate formal proof of compliance
     */
    std::string generate_formal_proof();
    
    /**
     * @brief Check if GPS currently meets accuracy requirement
     */
    bool is_within_tolerance() const;
    
    /**
     * @brief Get recent validation history
     */
    std::vector<GPSPositionValidationSample> get_validation_history(
        size_t max_samples = 100
    ) const;
    
    /**
     * @brief Register callback for out-of-tolerance events
     */
    void register_tolerance_violation_callback(
        std::function<void(const GPSPositionValidationSample&)> callback
    );
    
    /**
     * @brief Check if position should be validated based on quality
     */
    bool should_validate_position(const GPSQualityParams& quality) const;
    
    /**
     * @brief Reset validation statistics
     */
    void reset_statistics();
    
    /**
     * @brief Export certification data for DO-178C documentation
     */
    std::string export_certification_data() const;
    
    /**
     * @brief Perform self-test of validation algorithms
     */
    bool perform_self_test();
    
    /**
     * @brief Get per-constellation accuracy breakdown
     */
    std::map<std::string, GPSAccuracyMetrics> get_constellation_metrics() const;
    
private:
    GPSPositionValidationConfig config_;
    mutable std::mutex mutex_;
    
    // Validation history
    std::deque<GPSPositionValidationSample> validation_history_;
    
    // Current state
    GPSAccuracyMetrics current_metrics_;
    std::atomic<bool> within_tolerance_{true};
    
    // Certification tracking
    GPSCertificationEvidence certification_evidence_;
    std::deque<GPSPositionValidationSample> certification_samples_;
    
    // Per-constellation tracking
    std::map<std::string, std::deque<GPSPositionValidationSample>> 
        constellation_samples_;
    
    // Callbacks
    std::vector<std::function<void(const GPSPositionValidationSample&)>> 
        violation_callbacks_;
    
    // Statistical processing
    void update_metrics(const GPSPositionValidationSample& sample);
    void update_certification_evidence(const GPSPositionValidationSample& sample);
    void update_constellation_metrics(const GPSPositionValidationSample& sample);
    
    // Error calculation helpers
    void calculate_north_east_errors(
        double lat1_deg, double lon1_deg,
        double lat2_deg, double lon2_deg,
        double& north_error_m, double& east_error_m
    ) const;
    
    double calculate_cep(const std::vector<double>& horizontal_errors,
                        double percentile) const;
    
    // Formal verification
    bool verify_statistical_bounds() const;
    std::string generate_proof_hash(const std::string& proof_content) const;
};

/**
 * @brief Multi-receiver GPS validation coordinator
 * 
 * Manages validation of multiple GPS receivers with cross-validation
 * and integrity monitoring.
 */
class MultiReceiverGPSValidator {
public:
    MultiReceiverGPSValidator(const GPSPositionValidationConfig& config = {});
    
    /**
     * @brief Add GPS receiver to validation pool
     */
    void add_receiver(const std::string& receiver_id);
    
    /**
     * @brief Validate position from specific receiver
     */
    bool validate_receiver_position(
        const std::string& receiver_id,
        double measured_lat_deg,
        double measured_lon_deg,
        double measured_alt_m,
        const std::map<std::string, std::tuple<double, double, double>>& 
            all_positions,  // receiver_id -> (lat, lon, alt)
        const GPSPositionErrorValidation::GPSQualityParams& quality = {}
    );
    
    /**
     * @brief Get consolidated reference position using voting
     */
    std::optional<std::tuple<double, double, double>> get_reference_position(
        const std::map<std::string, std::tuple<double, double, double>>& positions,
        const std::string& exclude_receiver = ""
    ) const;
    
    /**
     * @brief Perform RAIM check across receivers
     */
    struct RAIMResult {
        bool integrity_available{false};
        double horizontal_protection_level_m{0.0};
        std::string faulty_receiver;  // Empty if no fault detected
    };
    
    RAIMResult perform_raim_check(
        const std::map<std::string, std::tuple<double, double, double>>& positions
    ) const;
    
    /**
     * @brief Get per-receiver validation status
     */
    std::map<std::string, bool> get_receiver_status() const;
    
    /**
     * @brief Get per-receiver accuracy metrics
     */
    std::map<std::string, GPSAccuracyMetrics> get_all_metrics() const;
    
private:
    std::map<std::string, std::unique_ptr<GPSPositionErrorValidation>> 
        receiver_validators_;
    mutable std::mutex mutex_;
    GPSPositionValidationConfig config_;
    
    // Position fusion algorithms
    std::tuple<double, double, double> weighted_least_squares_position(
        const std::map<std::string, std::tuple<double, double, double>>& positions,
        const std::map<std::string, double>& weights
    ) const;
};

} // namespace sensors
} // namespace autopilot