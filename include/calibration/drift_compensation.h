#ifndef DRIFT_COMPENSATION_H
#define DRIFT_COMPENSATION_H

/**
 * @file drift_compensation.h
 * @brief Long Term Drift Compensation Module for Safety Critical Sensors
 *
 * This module provides long term drift estimation and compensation for
 * sensor readings as required by SR-SIF-02 for DAL A advanced corrections
 * that affect flight control decisions.
 *
 * Drift types compensated:
 *   INS/gyroscope accumulated angular drift
 *   Accelerometer drift over time
 *   Sensor aging and wear induced drift
 *   Environmental drift from sustained conditions
 *   Electronic component aging drift
 *
 * Implements requirements:
 *   SR-SIF-02: Software shall meet DO-178C DAL A for advanced corrections
 *              or functions with direct effect on safety
 *   PR-SIF-03: Horizontal position error less than plus or minus 10m
 *   PR-SIF-06: Attitude estimation accuracy plus or minus 0.5 degrees
 *   PR-SIF-07: Heading estimation accuracy plus or minus 1 degree
 *   VR-SIF-04: GPS denied sensor fusion performance verification
 *   CR-SW-01: All DAL A software shall achieve MC/DC structural coverage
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
 * @brief Sensor types susceptible to drift
 */
enum class DriftSensitiveSensorType {
    INS_POSITION,           // INS position drift
    INS_VELOCITY,           // INS velocity drift
    INS_ATTITUDE,           // INS attitude drift
    GYRO_RATE_INTEGRATING,  // Rate integrating gyroscope
    GYRO_RING_LASER,        // Ring laser gyroscope
    GYRO_FIBER_OPTIC,       // Fiber optic gyroscope
    GYRO_MEMS,              // MEMS gyroscope
    ACCEL_NAVIGATION,       // Navigation grade accelerometer
    ACCEL_MEMS,             // MEMS accelerometer
    MAGNETOMETER,           // Magnetometer (heading)
    BARO_ALTIMETER,         // Barometric altimeter
    CLOCK_OSCILLATOR        // Time reference oscillator
};

/**
 * @brief Drift estimation method
 */
enum class DriftEstimationMethod {
    LINEAR_REGRESSION,      // Linear drift rate estimation
    KALMAN_FILTER,          // Kalman filter with drift state
    ALLAN_VARIANCE,         // Allan variance based characterization
    CROSS_REFERENCE,        // Cross reference with external source
    POLYNOMIAL_FIT,         // Polynomial drift model
    EXPONENTIAL_DECAY       // Exponential decay model for aging
};

/**
 * @brief Drift model parameters
 */
struct DriftModelParameters {
    std::string sensor_id;
    DriftSensitiveSensorType sensor_type = DriftSensitiveSensorType::GYRO_MEMS;
    DriftEstimationMethod estimation_method = DriftEstimationMethod::KALMAN_FILTER;

    // Linear drift model: drift = drift_rate * time
    double drift_rate = 0.0;            // Drift rate per second
    double drift_rate_uncertainty = 0.0;// Drift rate uncertainty

    // Random walk component (for gyros/accels)
    double random_walk = 0.0;           // Random walk coefficient
    double bias_instability = 0.0;      // Bias instability (1 sigma)

    // Polynomial drift coefficients (a0 + a1*t + a2*t^2 + ...)
    std::vector<double> polynomial_coefficients;

    // Operating limits
    double max_drift_rate = 0.0;        // Maximum allowable drift rate
    double max_accumulated_drift = 0.0; // Maximum accumulated drift
    double reset_threshold = 0.0;       // Drift level triggering reset

    // Time constants
    double drift_correlation_time_s = 3600.0;  // Drift correlation time
    double averaging_time_s = 60.0;            // Averaging time for estimation

    // Calibration metadata
    std::chrono::system_clock::time_point characterization_date;
    std::string characterization_method;
    double characterization_temperature_c = 15.0;
    bool parameters_valid = false;
};

/**
 * @brief Drift state maintained for each sensor
 */
struct DriftState {
    std::string sensor_id;

    // Current drift estimate
    double accumulated_drift = 0.0;     // Total accumulated drift
    double current_drift_rate = 0.0;    // Current estimated drift rate
    double drift_rate_variance = 0.0;   // Variance in drift rate estimate

    // Time tracking
    std::chrono::steady_clock::time_point reference_time;
    std::chrono::steady_clock::time_point last_update_time;
    double elapsed_time_s = 0.0;        // Time since reference

    // Kalman filter state for drift estimation
    double state_drift = 0.0;           // Drift state
    double state_drift_rate = 0.0;      // Drift rate state
    double covariance_drift = 1.0;      // Drift variance
    double covariance_drift_rate = 0.01;// Drift rate variance
    double covariance_cross = 0.0;      // Cross covariance

    // Filter quality indicators
    uint64_t update_count = 0;
    bool estimate_valid = false;
    bool drift_bounded = true;
    double estimation_confidence = 0.0;
};

/**
 * @brief Drift compensated sensor reading
 */
struct DriftCompensatedReading {
    std::string sensor_id;
    double raw_value = 0.0;             // Original uncorrected value
    double corrected_value = 0.0;       // Drift corrected value
    double drift_correction = 0.0;      // Drift correction applied
    double predicted_drift = 0.0;       // Predicted drift for next interval

    bool correction_applied = false;
    bool drift_bounded = true;          // Drift within acceptable bounds
    bool estimate_reliable = true;      // Drift estimate is reliable
    double correction_confidence = 1.0; // Confidence in correction (0 to 1)

    double time_since_reference_s = 0.0;// Time since drift reference
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Drift compensation statistics
 */
struct DriftCompensationStatistics {
    std::string sensor_id;
    uint64_t total_compensations = 0;
    uint64_t drift_resets = 0;
    uint64_t bound_exceeded_events = 0;

    double min_drift_rate_observed = 0.0;
    double max_drift_rate_observed = 0.0;
    double average_drift_rate = 0.0;
    double drift_rate_variance = 0.0;

    double max_accumulated_drift = 0.0;
    double current_accumulated_drift = 0.0;
    double total_compensation_applied = 0.0;

    double time_since_last_reset_s = 0.0;
    std::chrono::steady_clock::time_point first_sample_time;
    std::chrono::steady_clock::time_point last_update_time;
    std::chrono::steady_clock::time_point last_reset_time;
};

/**
 * @brief Configuration for drift compensation module
 */
struct DriftCompensationConfig {
    // Estimation parameters
    double estimation_update_rate_hz = 50.0;
    double process_noise_drift = 1e-6;      // Process noise for drift state
    double process_noise_drift_rate = 1e-9; // Process noise for drift rate
    double measurement_noise = 0.01;         // Measurement noise

    // Bounds and limits
    double max_drift_before_warning = 0.0;   // Warning threshold
    double max_drift_before_reset = 0.0;     // Automatic reset threshold
    double drift_rate_limit = 0.0;           // Max allowable drift rate

    // Reset behavior
    bool auto_reset_on_bound_exceed = true;
    bool reset_on_external_reference = true;
    double min_time_between_resets_s = 60.0;

    // GPS aided drift correction
    bool enable_gps_aided_correction = true;
    double gps_correction_gain = 0.1;        // Correction feedback gain
    double gps_validity_timeout_s = 5.0;     // GPS stale data timeout

    // Logging
    bool enable_statistics = true;
    bool log_drift_updates = false;          // Verbose drift logging
};

/**
 * @brief Drift Compensator
 *
 * Provides long term drift estimation and compensation for sensor readings.
 * This module is DAL A as it directly affects navigation and flight control
 * decisions per SR-SIF-02.
 *
 * The compensator maintains drift states for each registered sensor and
 * applies appropriate corrections based on estimated drift rates and
 * accumulated drift values.
 */
class DriftCompensator {
public:
    DriftCompensator();
    ~DriftCompensator();

    /**
     * @brief Initialize the drift compensator
     * @param config Configuration parameters
     * @return Status code
     */
    StatusCode initialize(const DriftCompensationConfig& config);

    /**
     * @brief Shutdown the drift compensator
     * @return Status code
     */
    StatusCode shutdown();

    /**
     * @brief Register a sensor for drift compensation
     * @param params Drift model parameters for the sensor
     * @return Status code
     */
    StatusCode registerSensor(const DriftModelParameters& params);

    /**
     * @brief Unregister a sensor
     * @param sensor_id Sensor identifier
     * @return Status code
     */
    StatusCode unregisterSensor(const std::string& sensor_id);

    /**
     * @brief Update drift model parameters
     * @param sensor_id Sensor identifier
     * @param params New drift parameters
     * @return Status code
     */
    StatusCode updateParameters(const std::string& sensor_id,
                                const DriftModelParameters& params);

    /**
     * @brief Apply drift compensation to a sensor reading
     * @param sensor_id Sensor identifier
     * @param raw_value Raw sensor reading
     * @return Drift compensated reading with metadata
     *
     * @requirement SR-SIF-02 DAL A advanced correction function
     */
    DriftCompensatedReading applyDriftCompensation(const std::string& sensor_id,
                                                    double raw_value);

    /**
     * @brief Update drift estimate with external reference
     * @param sensor_id Sensor identifier
     * @param measured_value Current sensor measurement
     * @param reference_value External reference value (e.g., GPS)
     * @param dt Time since last update in seconds
     * @return Status code
     *
     * @requirement VR-SIF-04 GPS aided drift correction
     */
    StatusCode updateDriftEstimate(const std::string& sensor_id,
                                   double measured_value,
                                   double reference_value,
                                   double dt);

    /**
     * @brief Propagate drift state forward in time
     * @param sensor_id Sensor identifier
     * @param dt Time step in seconds
     * @return Predicted accumulated drift
     */
    double propagateDrift(const std::string& sensor_id, double dt);

    /**
     * @brief Compensate INS position drift
     * @param raw_position_m Raw INS position in meters (x, y, z)
     * @param elapsed_time_s Time since INS alignment
     * @return Drift corrected position
     *
     * @requirement PR-SIF-03 Position error less than 10m
     */
    std::array<double, 3> compensateINSPositionDrift(
        const std::array<double, 3>& raw_position_m,
        double elapsed_time_s);

    /**
     * @brief Compensate INS velocity drift
     * @param raw_velocity_mps Raw INS velocity in m/s (vx, vy, vz)
     * @param elapsed_time_s Time since INS alignment
     * @return Drift corrected velocity
     */
    std::array<double, 3> compensateINSVelocityDrift(
        const std::array<double, 3>& raw_velocity_mps,
        double elapsed_time_s);

    /**
     * @brief Compensate gyro drift for attitude
     * @param raw_attitude Raw attitude (pitch, roll, yaw) in degrees
     * @param elapsed_time_s Time since gyro calibration
     * @return Drift corrected attitude
     *
     * @requirement PR-SIF-06 Attitude accuracy 0.5 degrees
     */
    Attitude compensateGyroDrift(const Attitude& raw_attitude,
                                 double elapsed_time_s);

    /**
     * @brief Compensate heading drift
     * @param raw_heading_deg Raw heading in degrees
     * @param elapsed_time_s Time since heading reference
     * @return Drift corrected heading
     *
     * @requirement PR-SIF-07 Heading accuracy 1 degree
     */
    double compensateHeadingDrift(double raw_heading_deg,
                                  double elapsed_time_s);

    /**
     * @brief Apply GPS aided drift correction
     * @param sensor_id Sensor identifier (typically INS)
     * @param gps_value GPS reference value
     * @param gps_accuracy GPS position accuracy estimate
     * @return Status code
     */
    StatusCode applyGPSAidedCorrection(const std::string& sensor_id,
                                       double gps_value,
                                       double gps_accuracy);

    /**
     * @brief Reset drift accumulation for a sensor
     * @param sensor_id Sensor identifier
     * @param new_reference_value New reference value (optional)
     * @return Status code
     */
    StatusCode resetDrift(const std::string& sensor_id,
                          std::optional<double> new_reference_value = std::nullopt);

    /**
     * @brief Reset all drift accumulators
     * @return Status code
     */
    StatusCode resetAllDrift();

    /**
     * @brief Get current drift state for a sensor
     * @param sensor_id Sensor identifier
     * @return Drift state if sensor registered
     */
    std::optional<DriftState> getDriftState(const std::string& sensor_id) const;

    /**
     * @brief Get drift model parameters for a sensor
     * @param sensor_id Sensor identifier
     * @return Model parameters if sensor registered
     */
    std::optional<DriftModelParameters> getDriftParameters(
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
    std::optional<DriftCompensationStatistics> getStatistics(
        const std::string& sensor_id) const;

    /**
     * @brief Get predicted drift at future time
     * @param sensor_id Sensor identifier
     * @param time_ahead_s Time ahead in seconds
     * @return Predicted drift value
     */
    double predictDrift(const std::string& sensor_id, double time_ahead_s) const;

    /**
     * @brief Check if drift is within acceptable bounds
     * @param sensor_id Sensor identifier
     * @return true if drift is bounded
     */
    bool isDriftBounded(const std::string& sensor_id) const;

    /**
     * @brief Get time until drift exceeds bounds
     * @param sensor_id Sensor identifier
     * @return Time in seconds, or negative if already exceeded
     */
    double getTimeToExceedBounds(const std::string& sensor_id) const;

    /**
     * @brief Set callback for drift bound exceeded events
     * @param callback Function called when drift exceeds bounds
     */
    void setDriftBoundCallback(
        std::function<void(const std::string& sensor_id,
                          double current_drift,
                          double bound)> callback);

    /**
     * @brief Set callback for automatic drift reset events
     * @param callback Function called when drift is auto reset
     */
    void setDriftResetCallback(
        std::function<void(const std::string& sensor_id,
                          double drift_at_reset,
                          const std::string& reason)> callback);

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
    DriftCompensationConfig config_;
    std::atomic<bool> initialized_{false};

    // Sensor data
    mutable std::mutex data_mutex_;
    std::unordered_map<std::string, DriftModelParameters> parameters_;
    std::unordered_map<std::string, DriftState> drift_states_;
    std::unordered_map<std::string, DriftCompensationStatistics> statistics_;

    // Reference values for relative drift
    std::unordered_map<std::string, double> reference_values_;

    // Drift rate history for trend analysis
    std::unordered_map<std::string, std::deque<std::pair<
        std::chrono::steady_clock::time_point, double>>> drift_rate_history_;
    static constexpr size_t MAX_DRIFT_HISTORY = 1000;

    // Callbacks
    std::function<void(const std::string&, double, double)> bound_callback_;
    std::function<void(const std::string&, double, const std::string&)> reset_callback_;

    // Internal methods
    double computeLinearDrift(const DriftModelParameters& params, double elapsed_s);
    double computePolynomialDrift(const DriftModelParameters& params, double elapsed_s);
    void kalmanPredict(DriftState& state, double dt,
                      const DriftModelParameters& params);
    void kalmanUpdate(DriftState& state, double innovation);
    void updateStatistics(const std::string& sensor_id,
                         const DriftCompensatedReading& reading);
    bool shouldAutoReset(const std::string& sensor_id) const;
    void notifyBoundExceeded(const std::string& sensor_id, double drift, double bound);
    void notifyReset(const std::string& sensor_id, double drift, const std::string& reason);

    // Default sensor IDs
    static constexpr const char* DEFAULT_INS_POS_ID = "ins_position";
    static constexpr const char* DEFAULT_INS_VEL_ID = "ins_velocity";
    static constexpr const char* DEFAULT_INS_ATT_ID = "ins_attitude";
    static constexpr const char* DEFAULT_GYRO_X_ID = "gyro_x_drift";
    static constexpr const char* DEFAULT_GYRO_Y_ID = "gyro_y_drift";
    static constexpr const char* DEFAULT_GYRO_Z_ID = "gyro_z_drift";
    static constexpr const char* DEFAULT_HEADING_ID = "heading_drift";
};

/**
 * @brief Factory for creating standard drift compensation configurations
 */
class DriftCompensationFactory {
public:
    /**
     * @brief Create compensator with default DAL A configuration
     * @return Unique pointer to compensator
     */
    static std::unique_ptr<DriftCompensator> createDALACompensator();

    /**
     * @brief Create drift parameters for navigation grade INS
     * @param sensor_id Sensor identifier
     * @return Pre configured parameters
     */
    static DriftModelParameters createNavigationINSParameters(
        const std::string& sensor_id);

    /**
     * @brief Create drift parameters for tactical grade INS
     * @param sensor_id Sensor identifier
     * @return Pre configured parameters
     */
    static DriftModelParameters createTacticalINSParameters(
        const std::string& sensor_id);

    /**
     * @brief Create drift parameters for MEMS IMU
     * @param sensor_id Sensor identifier
     * @return Pre configured parameters
     */
    static DriftModelParameters createMEMSIMUParameters(
        const std::string& sensor_id);

    /**
     * @brief Create drift parameters for ring laser gyro
     * @param sensor_id Sensor identifier
     * @return Pre configured parameters
     */
    static DriftModelParameters createRLGParameters(
        const std::string& sensor_id);

    /**
     * @brief Create drift parameters for fiber optic gyro
     * @param sensor_id Sensor identifier
     * @return Pre configured parameters
     */
    static DriftModelParameters createFOGParameters(
        const std::string& sensor_id);

    /**
     * @brief Register standard INS sensor suite
     * @param compensator Drift compensator instance
     */
    static void registerStandardINSSensors(DriftCompensator& compensator);
};

} // namespace calibration
} // namespace ap

#endif // DRIFT_COMPENSATION_H
