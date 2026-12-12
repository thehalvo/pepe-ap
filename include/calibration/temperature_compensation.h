#ifndef TEMPERATURE_COMPENSATION_H
#define TEMPERATURE_COMPENSATION_H

/**
 * @file temperature_compensation.h
 * @brief Temperature Compensation Module for Safety Critical Sensors
 *
 * This module provides temperature based corrections to sensor readings
 * as required by SR-SIF-02 for DAL A advanced corrections that affect
 * flight control decisions.
 *
 * Temperature effects compensated:
 *   Air density variations affecting airspeed/altitude measurements
 *   Sensor electronics thermal drift
 *   Mechanical expansion/contraction of sensor elements
 *   Reference voltage/current temperature sensitivity
 *
 * Implements requirements:
 *   SR-SIF-02: Software shall meet DO-178C DAL A for advanced corrections
 *              or functions with direct effect on safety
 *   FR-FEP-01: Monitor aircraft speed relative to operating limits
 *   FR-FEP-05: Intervene when aircraft approaches safe operating limits
 *   DR-SIF-01: Input data validation including range and rate checks
 *   CR-SW-01: All DAL A software shall achieve MC/DC structural coverage
 *
 * Reference Standards:
 *   DO-178C Software Considerations in Airborne Systems
 *   ARP4754A Guidelines for Development of Civil Aircraft and Systems
 */

#include "ap_types.h"
#include <atomic>
#include <chrono>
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
 * @brief Sensor types requiring temperature compensation
 */
enum class TemperatureSensitiveSensorType {
    PITOT_STATIC,           // Pitot static system (airspeed, altitude)
    ANGLE_OF_ATTACK,        // Angle of attack vanes/probes
    INERTIAL_GYRO,          // Gyroscope sensors
    INERTIAL_ACCELEROMETER, // Accelerometer sensors
    PRESSURE_TRANSDUCER,    // Static/dynamic pressure transducers
    TEMPERATURE_PROBE,      // Outside air temperature (OAT) probes
    GPS_RECEIVER,           // GPS receiver electronics
    RADAR_ALTIMETER,        // Radio altimeter electronics
    MAGNETOMETER            // Magnetic heading sensors
};

/**
 * @brief Temperature compensation model type
 */
enum class CompensationModelType {
    LINEAR,                 // Linear: y = a + b*T
    POLYNOMIAL,             // Polynomial: y = a0 + a1*T + a2*T^2 + ...
    PIECEWISE_LINEAR,       // Piecewise linear lookup table
    EXPONENTIAL,            // Exponential: y = a * exp(b*T)
    CUSTOM                  // Custom user defined model
};

/**
 * @brief Temperature compensation coefficients
 */
struct TemperatureCoefficients {
    std::string sensor_id;
    TemperatureSensitiveSensorType sensor_type = TemperatureSensitiveSensorType::PITOT_STATIC;
    CompensationModelType model_type = CompensationModelType::LINEAR;

    // Linear/polynomial coefficients (a0, a1, a2, ...)
    std::vector<double> polynomial_coefficients;

    // Piecewise linear lookup table
    struct LookupPoint {
        double temperature_c;
        double correction_factor;
    };
    std::vector<LookupPoint> lookup_table;

    // Operating temperature range
    double min_operating_temp_c = -55.0;  // Min operating temperature
    double max_operating_temp_c = 85.0;   // Max operating temperature
    double reference_temp_c = 15.0;       // Reference calibration temperature

    // Calibration metadata
    std::chrono::system_clock::time_point calibration_date;
    std::string calibration_method;
    double calibration_uncertainty = 0.0;

    // Validity
    bool coefficients_valid = false;
};

/**
 * @brief Temperature compensated sensor reading
 */
struct TemperatureCompensatedReading {
    std::string sensor_id;
    double raw_value = 0.0;                    // Original uncorrected value
    double corrected_value = 0.0;              // Temperature corrected value
    double correction_applied = 0.0;           // Magnitude of correction
    double sensor_temperature_c = 15.0;        // Sensor temperature used
    double ambient_temperature_c = 15.0;       // Ambient OAT if different
    bool correction_applied_flag = false;      // Correction was applied
    bool within_operating_range = true;        // Temperature within valid range
    bool correction_valid = true;              // Correction computation succeeded
    double correction_confidence = 1.0;        // Confidence in correction (0 to 1)
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Temperature compensation statistics
 */
struct TemperatureCompensationStatistics {
    std::string sensor_id;
    uint64_t total_corrections_applied = 0;
    uint64_t out_of_range_events = 0;
    uint64_t correction_failures = 0;

    double min_correction_applied = 0.0;
    double max_correction_applied = 0.0;
    double average_correction = 0.0;
    double correction_variance = 0.0;

    double min_temperature_observed_c = 0.0;
    double max_temperature_observed_c = 0.0;
    double average_temperature_c = 0.0;

    std::chrono::steady_clock::time_point first_correction_time;
    std::chrono::steady_clock::time_point last_correction_time;
};

/**
 * @brief Configuration for temperature compensation module
 */
struct TemperatureCompensationConfig {
    // Operating limits
    double max_correction_magnitude = 0.1;     // Max correction as fraction of value
    double out_of_range_margin_c = 5.0;        // Margin before declaring out of range
    bool enable_extrapolation = false;         // Allow extrapolation beyond cal range

    // Timing
    double min_update_interval_ms = 20.0;      // Minimum time between updates
    double temperature_filter_tau_s = 1.0;     // Temperature filter time constant

    // Fault handling
    bool fail_safe_on_temp_invalid = true;     // Use uncompensated on temp failure
    double default_temperature_c = 15.0;       // Default temp if no valid reading

    // Logging
    bool enable_statistics = true;
    bool log_out_of_range_events = true;
};

/**
 * @brief Temperature Compensation Module
 *
 * Provides temperature based corrections for sensor readings to compensate
 * for thermal effects on sensor accuracy. This module is DAL A as it
 * directly affects flight control decisions per SR-SIF-02.
 *
 * The module maintains calibration coefficients for each registered sensor
 * and applies appropriate corrections based on current temperature readings.
 */
class TemperatureCompensator {
public:
    TemperatureCompensator();
    ~TemperatureCompensator();

    /**
     * @brief Initialize the temperature compensator
     * @param config Configuration parameters
     * @return Status code
     */
    StatusCode initialize(const TemperatureCompensationConfig& config);

    /**
     * @brief Shutdown the temperature compensator
     * @return Status code
     */
    StatusCode shutdown();

    /**
     * @brief Register a sensor for temperature compensation
     * @param coefficients Calibration coefficients for the sensor
     * @return Status code
     */
    StatusCode registerSensor(const TemperatureCoefficients& coefficients);

    /**
     * @brief Unregister a sensor
     * @param sensor_id Sensor identifier
     * @return Status code
     */
    StatusCode unregisterSensor(const std::string& sensor_id);

    /**
     * @brief Update temperature calibration coefficients
     * @param sensor_id Sensor identifier
     * @param coefficients New calibration coefficients
     * @return Status code
     */
    StatusCode updateCoefficients(const std::string& sensor_id,
                                  const TemperatureCoefficients& coefficients);

    /**
     * @brief Apply temperature compensation to a sensor reading
     * @param sensor_id Sensor identifier
     * @param raw_value Raw sensor reading
     * @param temperature_c Current temperature in Celsius
     * @return Temperature compensated reading with metadata
     *
     * @requirement SR-SIF-02 DAL A advanced correction function
     * @requirement DR-SIF-01 Input data validation
     */
    TemperatureCompensatedReading applyTemperatureCompensation(
        const std::string& sensor_id,
        double raw_value,
        double temperature_c);

    /**
     * @brief Apply compensation to airspeed reading
     * @param raw_airspeed_kts Raw airspeed in knots
     * @param oat_c Outside air temperature in Celsius
     * @param altitude_ft Pressure altitude in feet
     * @return Compensated airspeed in knots
     *
     * @requirement FR-FEP-01 Monitor aircraft speed
     * @requirement SR-SIF-02 DAL A advanced correction
     */
    double compensateAirspeed(double raw_airspeed_kts, double oat_c, double altitude_ft);

    /**
     * @brief Apply compensation to altitude reading
     * @param raw_altitude_ft Raw pressure altitude in feet
     * @param oat_c Outside air temperature in Celsius
     * @return Compensated altitude in feet
     *
     * @requirement SR-SIF-02 DAL A advanced correction
     */
    double compensateAltitude(double raw_altitude_ft, double oat_c);

    /**
     * @brief Apply compensation to angle of attack reading
     * @param raw_aoa_deg Raw AoA in degrees
     * @param sensor_temp_c Sensor element temperature in Celsius
     * @return Compensated AoA in degrees
     *
     * @requirement FR-FEP-05 Flight envelope protection
     * @requirement SR-SIF-02 DAL A advanced correction
     */
    double compensateAngleOfAttack(double raw_aoa_deg, double sensor_temp_c);

    /**
     * @brief Apply compensation to inertial sensor readings
     * @param raw_value Raw gyro or accelerometer reading
     * @param sensor_temp_c Sensor temperature in Celsius
     * @param sensor_type INERTIAL_GYRO or INERTIAL_ACCELEROMETER
     * @return Compensated reading
     *
     * @requirement SR-SIF-02 DAL A advanced correction
     */
    double compensateInertialSensor(double raw_value, double sensor_temp_c,
                                    TemperatureSensitiveSensorType sensor_type);

    /**
     * @brief Calculate ISA temperature at given altitude
     * @param altitude_ft Pressure altitude in feet
     * @return ISA temperature in Celsius
     */
    double calculateISATemperature(double altitude_ft) const;

    /**
     * @brief Calculate temperature deviation from ISA
     * @param oat_c Actual outside air temperature
     * @param altitude_ft Pressure altitude in feet
     * @return Temperature deviation from ISA in Celsius
     */
    double calculateISADeviation(double oat_c, double altitude_ft) const;

    /**
     * @brief Calculate air density ratio accounting for temperature
     * @param altitude_ft Pressure altitude in feet
     * @param oat_c Outside air temperature in Celsius
     * @return Density ratio (rho/rho_0)
     */
    double calculateDensityRatio(double altitude_ft, double oat_c) const;

    /**
     * @brief Get registered sensor coefficients
     * @param sensor_id Sensor identifier
     * @return Coefficients if sensor is registered
     */
    std::optional<TemperatureCoefficients> getCoefficients(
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
    std::optional<TemperatureCompensationStatistics> getStatistics(
        const std::string& sensor_id) const;

    /**
     * @brief Get aggregated statistics for all sensors
     * @return Map of sensor ID to statistics
     */
    std::unordered_map<std::string, TemperatureCompensationStatistics>
    getAllStatistics() const;

    /**
     * @brief Check if sensor is within operating temperature range
     * @param sensor_id Sensor identifier
     * @param temperature_c Current temperature
     * @return true if within range
     */
    bool isWithinOperatingRange(const std::string& sensor_id,
                                double temperature_c) const;

    /**
     * @brief Set callback for out of range temperature events
     * @param callback Function called when temp out of range
     */
    void setOutOfRangeCallback(
        std::function<void(const std::string& sensor_id,
                          double temperature_c,
                          double min_temp,
                          double max_temp)> callback);

    /**
     * @brief Perform built in self test of compensation algorithms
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
    TemperatureCompensationConfig config_;
    std::atomic<bool> initialized_{false};

    // Sensor data
    mutable std::mutex data_mutex_;
    std::unordered_map<std::string, TemperatureCoefficients> coefficients_;
    std::unordered_map<std::string, TemperatureCompensationStatistics> statistics_;

    // Filtered temperature values per sensor
    std::unordered_map<std::string, double> filtered_temperatures_;
    std::unordered_map<std::string, std::chrono::steady_clock::time_point> last_update_times_;
    std::unordered_map<std::string, bool> has_temperature_sample_;

    // Callbacks
    std::function<void(const std::string&, double, double, double)> out_of_range_callback_;

    // Internal computation methods
    double computeLinearCompensation(const TemperatureCoefficients& coef,
                                     double raw_value, double temp_c);
    double computePolynomialCompensation(const TemperatureCoefficients& coef,
                                         double raw_value, double temp_c);
    double computePiecewiseCompensation(const TemperatureCoefficients& coef,
                                        double raw_value, double temp_c);
    double computeExponentialCompensation(const TemperatureCoefficients& coef,
                                          double raw_value, double temp_c);

    // Filter temperature reading
    double filterTemperature(const std::string& sensor_id, double raw_temp_c);

    // Update statistics
    void updateStatistics(const std::string& sensor_id,
                         const TemperatureCompensatedReading& reading);

    // Atmospheric calculations
    static constexpr double SEA_LEVEL_TEMP_K = 288.15;
    static constexpr double TEMP_LAPSE_RATE_K_PER_M = -0.0065;
    static constexpr double SEA_LEVEL_PRESSURE_PA = 101325.0;
    static constexpr double TROPOPAUSE_FT = 36089.0;
    static constexpr double TROPOPAUSE_TEMP_K = 216.65;
    static constexpr double FEET_TO_METERS = 0.3048;
    static constexpr double GAS_CONSTANT_R = 287.05;
    static constexpr double GRAVITY_M_S2 = 9.80665;
};

/**
 * @brief Factory for creating standard temperature compensation configurations
 *
 * Provides factory methods for creating temperature compensation coefficients
 * for various sensor types. Supports both generic fallback coefficients and
 * aircraft specific calibration data through optional AircraftType parameter.
 *
 * @requirement SR-SIF-02 DAL A advanced sensor corrections
 * @requirement DR-SIF-01 Input data validation
 */
class TemperatureCompensationFactory {
public:
    /**
     * @brief Create compensator with default DAL A configuration
     * @return Unique pointer to compensator
     */
    static std::unique_ptr<TemperatureCompensator> createDALACompensator();

    /**
     * @brief Create standard coefficients for pitot static system
     * @param sensor_id Sensor identifier
     * @return Pre configured coefficients with generic fallback values
     *
     * @note Use createPitotStaticCoefficients with AircraftType for
     *       aircraft specific calibration data per SR-SIF-02
     */
    static TemperatureCoefficients createPitotStaticCoefficients(
        const std::string& sensor_id);

    /**
     * @brief Create standard coefficients for AoA sensor
     * @param sensor_id Sensor identifier
     * @return Pre configured coefficients with generic fallback values
     *
     * @note Use createAoACoefficients with AircraftType for
     *       aircraft specific calibration data per FR-SIF-03
     */
    static TemperatureCoefficients createAoACoefficients(
        const std::string& sensor_id);

    /**
     * @brief Create standard coefficients for gyroscope
     * @param sensor_id Sensor identifier
     * @return Pre configured coefficients with generic fallback values
     *
     * @note Use createGyroCoefficients with AircraftType for
     *       aircraft specific calibration data per FR-SIF-02
     */
    static TemperatureCoefficients createGyroCoefficients(
        const std::string& sensor_id);

    /**
     * @brief Create standard coefficients for accelerometer
     * @param sensor_id Sensor identifier
     * @return Pre configured coefficients with generic fallback values
     *
     * @note Use createAccelerometerCoefficients with AircraftType for
     *       aircraft specific calibration data per FR-SIF-02
     */
    static TemperatureCoefficients createAccelerometerCoefficients(
        const std::string& sensor_id);
};

} // namespace calibration
} // namespace ap

#endif // TEMPERATURE_COMPENSATION_H
