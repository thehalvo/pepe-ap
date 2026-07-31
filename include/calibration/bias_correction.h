#ifndef BIAS_CORRECTION_H
#define BIAS_CORRECTION_H

/**
 * @file bias_correction.h
 * @brief Sensor Bias Correction Module for Safety Critical Sensors
 *
 * This module provides bias estimation and correction for sensor readings
 * as required by SR-SIF-02 for DAL A advanced corrections that affect
 * flight control decisions.
 *
 * Bias types corrected:
 *   Static offset bias from manufacturing tolerances
 *   Installation induced bias from sensor mounting
 *   Environmental bias from pressure, humidity effects
 *   Electronic bias from ADC offsets, reference drift
 *   Scale factor errors (treated as multiplicative bias)
 *
 * Implements requirements:
 *   SR-SIF-02: Software shall meet DO-178C DAL A for advanced corrections
 *              or functions with direct effect on safety
 *   DR-SIF-01: Input data validation including range and rate checks
 *   DR-SIF-03: Configurable sensor weighting for fusion algorithms
 *   CR-SW-01: All DAL A software shall achieve MC/DC structural coverage
 *   PR-SIF-02: Airspeed measurement accuracy of plus or minus 3 knots
 *   PR-SIF-06: Attitude estimation accuracy of plus or minus 0.5 degrees
 *
 * Reference Standards:
 *   DO-178C Software Considerations in Airborne Systems
 *   ARP4754A Guidelines for Development of Civil Aircraft and Systems
 */

#include "ap_types.h"
#include <atomic>
#include <chrono>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {
namespace calibration {

/**
 * @brief Sensor types requiring bias correction
 */
enum class BiasSensitiveSensorType {
    AIRSPEED_PITOT,         // Pitot based airspeed
    AIRSPEED_GPS_DERIVED,   // GPS derived airspeed
    ALTITUDE_BARO,          // Barometric altitude
    ALTITUDE_RADAR,         // Radar altimeter
    AOA_VANE,               // Angle of attack vane
    AOA_PROBE,              // Angle of attack probe
    SIDESLIP_VANE,          // Sideslip angle vane
    GYRO_PITCH,             // Pitch rate gyroscope
    GYRO_ROLL,              // Roll rate gyroscope
    GYRO_YAW,               // Yaw rate gyroscope
    ACCEL_X,                // X axis accelerometer
    ACCEL_Y,                // Y axis accelerometer
    ACCEL_Z,                // Z axis accelerometer
    MAGNETOMETER_X,         // Magnetometer X axis
    MAGNETOMETER_Y,         // Magnetometer Y axis
    MAGNETOMETER_Z          // Magnetometer Z axis
};

/**
 * @brief Bias estimation method
 */
enum class BiasEstimationMethod {
    STATIC_CALIBRATION,     // Fixed bias from ground calibration
    KALMAN_FILTER,          // Kalman filter based online estimation
    MOVING_AVERAGE,         // Moving average of error residuals
    RECURSIVE_LEAST_SQUARES,// RLS adaptive estimation
    REFERENCE_COMPARISON,   // Comparison to reference source
    CROSS_SENSOR_FUSION     // Cross sensor consistency based
};

/**
 * @brief Bias correction parameters for a sensor
 */
struct BiasParameters {
    std::string sensor_id;
    BiasSensitiveSensorType sensor_type = BiasSensitiveSensorType::AIRSPEED_PITOT;
    BiasEstimationMethod estimation_method = BiasEstimationMethod::STATIC_CALIBRATION;

    // Static bias components
    double offset_bias = 0.0;           // Additive offset bias
    double scale_factor = 1.0;          // Multiplicative scale factor (1.0 = unity)
    double nonlinearity_coef = 0.0;     // Nonlinearity coefficient

    // Bias uncertainty
    double offset_bias_uncertainty = 0.0;
    double scale_factor_uncertainty = 0.0;

    // Operating limits for bias estimation
    double max_offset_bias = 0.0;       // Maximum allowable offset bias
    double max_scale_factor_error = 0.1;// Maximum scale factor deviation from 1.0
    double bias_rate_limit = 0.0;       // Maximum bias change rate per second

    // Calibration metadata
    std::chrono::system_clock::time_point calibration_date;
    std::string calibration_facility;
    double calibration_temperature_c = 15.0;
    bool parameters_valid = false;
};

/**
 * @brief Kalman filter state for online bias estimation
 */
struct BiasKalmanState {
    double offset_estimate = 0.0;       // Current offset bias estimate
    double scale_estimate = 1.0;        // Current scale factor estimate
    double offset_variance = 1.0;       // Offset estimate variance
    double scale_variance = 0.01;       // Scale estimate variance
    double covariance = 0.0;            // Cross covariance
    double covariance_drift = 0.0;      // Drift covariance
    double covariance_drift_rate = 0.0; // Drift rate covariance
    double covariance_cross = 0.0;      // Additional cross covariance

    // Process noise parameters
    double offset_process_noise = 1e-6;
    double scale_process_noise = 1e-8;

    // Measurement noise
    double measurement_noise = 0.01;

    // Filter state
    uint64_t update_count = 0;
    bool filter_converged = false;
    double convergence_threshold = 0.001;
};

/**
 * @brief Bias corrected sensor reading
 */
struct BiasCorrectedReading {
    std::string sensor_id;
    double raw_value = 0.0;             // Original uncorrected value
    double corrected_value = 0.0;       // Bias corrected value
    double offset_correction = 0.0;     // Offset correction applied
    double scale_correction = 0.0;      // Scale correction applied
    double total_correction = 0.0;      // Total correction magnitude

    bool correction_applied = false;
    bool within_limits = true;          // Correction within allowable limits
    bool bias_stable = true;            // Bias estimate is stable
    double correction_confidence = 1.0; // Confidence in correction (0 to 1)

    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Bias correction statistics
 */
struct BiasCorrectionStatistics {
    std::string sensor_id;
    uint64_t total_corrections = 0;
    uint64_t limit_exceeded_events = 0;
    uint64_t filter_resets = 0;

    double current_offset_estimate = 0.0;
    double current_scale_estimate = 1.0;
    double offset_estimate_variance = 0.0;
    double scale_estimate_variance = 0.0;

    double min_offset_observed = 0.0;
    double max_offset_observed = 0.0;
    double average_offset = 0.0;
    double offset_stability_metric = 0.0;

    std::chrono::steady_clock::time_point last_calibration;
    std::chrono::steady_clock::time_point last_update;
};

/**
 * @brief Configuration for bias correction module
 */
struct BiasCorrectionConfig {
    // Online estimation
    bool enable_online_estimation = true;
    double estimation_update_rate_hz = 50.0;
    double filter_convergence_threshold = 0.001;
    uint32_t min_samples_for_convergence = 100;

    // Limits and validation
    double max_correction_magnitude = 0.05;  // Max correction as fraction
    double bias_stability_threshold = 0.01;  // Stability metric threshold
    double outlier_rejection_sigma = 3.0;    // Reject outliers beyond N sigma

    // Fault handling
    bool reset_on_large_transient = true;
    double transient_threshold = 0.1;
    bool use_static_bias_on_failure = true;

    // Logging
    bool enable_statistics = true;
    bool log_bias_updates = true;
};

/**
 * @brief Sensor Bias Corrector
 *
 * Provides bias estimation and correction for sensor readings. This module
 * is DAL A as it directly affects flight control decisions per SR-SIF-02.
 *
 * The corrector maintains bias estimates for each registered sensor using
 * either static calibration values or online estimation algorithms.
 */
class SensorBiasCorrector {
public:
    SensorBiasCorrector();
    ~SensorBiasCorrector();

    /**
     * @brief Initialize the bias corrector
     * @param config Configuration parameters
     * @return Status code
     */
    StatusCode initialize(const BiasCorrectionConfig& config);

    /**
     * @brief Shutdown the bias corrector
     * @return Status code
     */
    StatusCode shutdown();

    /**
     * @brief Register a sensor for bias correction
     * @param params Bias parameters for the sensor
     * @return Status code
     */
    StatusCode registerSensor(const BiasParameters& params);

    /**
     * @brief Unregister a sensor
     * @param sensor_id Sensor identifier
     * @return Status code
     */
    StatusCode unregisterSensor(const std::string& sensor_id);

    /**
     * @brief Update bias calibration parameters
     * @param sensor_id Sensor identifier
     * @param params New bias parameters
     * @return Status code
     */
    StatusCode updateParameters(const std::string& sensor_id,
                                const BiasParameters& params);

    /**
     * @brief Apply bias correction to a sensor reading
     * @param sensor_id Sensor identifier
     * @param raw_value Raw sensor reading
     * @return Bias corrected reading with metadata
     *
     * @requirement SR-SIF-02 DAL A advanced correction function
     * @requirement DR-SIF-01 Input data validation
     */
    BiasCorrectedReading applySensorBiasCorrection(const std::string& sensor_id,
                                                    double raw_value);

    /**
     * @brief Update online bias estimate with reference value
     * @param sensor_id Sensor identifier
     * @param measured_value Measured sensor value
     * @param reference_value Reference (truth) value
     * @param dt Time since last update in seconds
     * @return Status code
     *
     * @requirement DR-SIF-03 Configurable sensor weighting
     */
    StatusCode updateBiasEstimate(const std::string& sensor_id,
                                  double measured_value,
                                  double reference_value,
                                  double dt);

    /**
     * @brief Update bias estimate using Kalman filter
     * @param sensor_id Sensor identifier
     * @param innovation Measurement innovation (error residual)
     * @param dt Time since last update
     * @return Status code
     */
    StatusCode updateKalmanBias(const std::string& sensor_id,
                                double innovation,
                                double dt);

    /**
     * @brief Correct airspeed reading for pitot system bias
     * @param raw_airspeed_kts Raw airspeed in knots
     * @param sensor_id Optional specific sensor ID
     * @return Corrected airspeed in knots
     *
     * @requirement PR-SIF-02 Airspeed accuracy plus or minus 3 knots
     */
    double correctAirspeedBias(double raw_airspeed_kts,
                               const std::string& sensor_id = "pitot_primary");

    /**
     * @brief Correct attitude reading for gyro/accel bias
     * @param raw_attitude Raw attitude (pitch, roll, yaw) in degrees
     * @return Corrected attitude in degrees
     *
     * @requirement PR-SIF-06 Attitude accuracy plus or minus 0.5 degrees
     */
    Attitude correctAttitudeBias(const Attitude& raw_attitude);

    /**
     * @brief Correct angle of attack for sensor bias
     * @param raw_aoa_deg Raw AoA in degrees
     * @param sensor_id Sensor identifier
     * @return Corrected AoA in degrees
     */
    double correctAoABias(double raw_aoa_deg,
                          const std::string& sensor_id = "aoa_primary");

    /**
     * @brief Correct inertial rate for gyro bias
     * @param raw_rate_dps Raw rate in degrees per second
     * @param axis GYRO_PITCH, GYRO_ROLL, or GYRO_YAW
     * @return Corrected rate in degrees per second
     */
    double correctGyroBias(double raw_rate_dps, BiasSensitiveSensorType axis);

    /**
     * @brief Correct acceleration for accelerometer bias
     * @param raw_accel_g Raw acceleration in g
     * @param axis ACCEL_X, ACCEL_Y, or ACCEL_Z
     * @return Corrected acceleration in g
     */
    double correctAccelBias(double raw_accel_g, BiasSensitiveSensorType axis);

    /**
     * @brief Reset bias estimate for a sensor
     * @param sensor_id Sensor identifier
     * @return Status code
     */
    StatusCode resetBiasEstimate(const std::string& sensor_id);

    /**
     * @brief Reset all bias estimates
     * @return Status code
     */
    StatusCode resetAllBiasEstimates();

    /**
     * @brief Get current bias parameters for a sensor
     * @param sensor_id Sensor identifier
     * @return Bias parameters if sensor registered
     */
    std::optional<BiasParameters> getBiasParameters(
        const std::string& sensor_id) const;

    /**
     * @brief Get Kalman filter state for a sensor
     * @param sensor_id Sensor identifier
     * @return Kalman state if using Kalman estimation
     */
    std::optional<BiasKalmanState> getKalmanState(
        const std::string& sensor_id) const;

    /**
     * @brief Get all registered sensor IDs
     * @return Vector of sensor identifiers
     */
    std::vector<std::string> getRegisteredSensors() const;

    /**
     * @brief Get statistics for a sensor
     * @param sensor_id Sensor identifier
     * @return Statistics if available
     */
    std::optional<BiasCorrectionStatistics> getStatistics(
        const std::string& sensor_id) const;

    /**
     * @brief Check if bias estimate has converged
     * @param sensor_id Sensor identifier
     * @return true if converged
     */
    bool isBiasEstimateConverged(const std::string& sensor_id) const;

    /**
     * @brief Check if bias is within allowable limits
     * @param sensor_id Sensor identifier
     * @return true if within limits
     */
    bool isBiasWithinLimits(const std::string& sensor_id) const;

    /**
     * @brief Get bias stability metric (lower is more stable)
     * @param sensor_id Sensor identifier
     * @return Stability metric or negative if unavailable
     */
    double getBiasStabilityMetric(const std::string& sensor_id) const;

    /**
     * @brief Set callback for bias limit exceeded events
     * @param callback Function called when bias exceeds limits
     */
    void setBiasLimitCallback(
        std::function<void(const std::string& sensor_id,
                          double current_bias,
                          double limit)> callback);

    /**
     * @brief Set callback for bias convergence events
     * @param callback Function called when bias estimate converges
     */
    void setBiasConvergenceCallback(
        std::function<void(const std::string& sensor_id,
                          double final_offset,
                          double final_scale)> callback);

    /**
     * @brief Perform built in self test
     * @return Status code indicating test result
     *
     * @requirement SR-SIF-04 Run built in self tests at power up
     */
    StatusCode performSelfTest();

    /**
     * @brief Generate certification compliance report
     * @param output_path Path for report output
     * @return Status code
     */
    StatusCode generateComplianceReport(const std::string& output_path);

private:
    // Configuration
    BiasCorrectionConfig config_;
    std::atomic<bool> initialized_{false};

    // Sensor data
    mutable std::mutex data_mutex_;
    std::unordered_map<std::string, BiasParameters> parameters_;
    std::unordered_map<std::string, BiasKalmanState> kalman_states_;
    std::unordered_map<std::string, BiasCorrectionStatistics> statistics_;

    // Innovation history for outlier detection
    std::unordered_map<std::string, std::deque<double>> innovation_history_;
    static constexpr size_t MAX_INNOVATION_HISTORY = 100;

    // Callbacks
    std::function<void(const std::string&, double, double)> limit_callback_;
    std::function<void(const std::string&, double, double)> convergence_callback_;

    // Internal methods
    double applyStaticCorrection(const BiasParameters& params, double raw_value);
    void kalmanPredict(BiasKalmanState& state, double dt);
    void kalmanUpdate(BiasKalmanState& state, double innovation);
    bool isOutlier(const std::string& sensor_id, double innovation);
    void updateStatistics(const std::string& sensor_id,
                         const BiasCorrectedReading& reading);
    double computeStabilityMetric(const std::string& sensor_id) const;

    // Default sensor IDs for common sensors
    static constexpr const char* DEFAULT_PITOT_ID = "pitot_primary";
    static constexpr const char* DEFAULT_AOA_ID = "aoa_primary";
    static constexpr const char* DEFAULT_GYRO_PITCH_ID = "gyro_pitch";
    static constexpr const char* DEFAULT_GYRO_ROLL_ID = "gyro_roll";
    static constexpr const char* DEFAULT_GYRO_YAW_ID = "gyro_yaw";
    static constexpr const char* DEFAULT_ACCEL_X_ID = "accel_x";
    static constexpr const char* DEFAULT_ACCEL_Y_ID = "accel_y";
    static constexpr const char* DEFAULT_ACCEL_Z_ID = "accel_z";
};

/**
 * @brief Factory for creating standard bias correction configurations
 */
class BiasCorrectionFactory {
public:
    /**
     * @brief Create corrector with default DAL A configuration
     * @return Unique pointer to corrector
     */
    static std::unique_ptr<SensorBiasCorrector> createDALACorrector();

    /**
     * @brief Create standard parameters for pitot airspeed sensor
     * @param sensor_id Sensor identifier
     * @return Pre configured parameters
     */
    static BiasParameters createPitotParameters(const std::string& sensor_id);

    /**
     * @brief Create standard parameters for AoA sensor
     * @param sensor_id Sensor identifier
     * @return Pre configured parameters
     */
    static BiasParameters createAoAParameters(const std::string& sensor_id);

    /**
     * @brief Create standard parameters for rate gyroscope
     * @param sensor_id Sensor identifier
     * @param axis GYRO_PITCH, GYRO_ROLL, or GYRO_YAW
     * @return Pre configured parameters
     */
    static BiasParameters createGyroParameters(const std::string& sensor_id,
                                                BiasSensitiveSensorType axis);

    /**
     * @brief Create standard parameters for accelerometer
     * @param sensor_id Sensor identifier
     * @param axis ACCEL_X, ACCEL_Y, or ACCEL_Z
     * @return Pre configured parameters
     */
    static BiasParameters createAccelParameters(const std::string& sensor_id,
                                                 BiasSensitiveSensorType axis);

    /**
     * @brief Register standard aviation sensor suite
     * @param corrector Bias corrector instance
     */
    static void registerStandardSensors(SensorBiasCorrector& corrector);
};

} // namespace calibration
} // namespace ap

#endif // BIAS_CORRECTION_H
