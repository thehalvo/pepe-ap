#ifndef AOA_VOLTAGE_CALIBRATION_H
#define AOA_VOLTAGE_CALIBRATION_H

/**
 * @file aoa_voltage_calibration.h
 * @brief AoA Sensor Voltage to Angle Calibration Data and Conversion
 *
 * Provides production level voltage to angle calibration for AoA sensors
 * including polynomial transfer functions, temperature compensation,
 * and position error correction.
 *
 * Implements requirements:
 *   FR-SIF-03: Accept real time data from angle of attack sensors
 *   PR-SIF-06: Maintain attitude estimation accuracy of plus or minus 0.5 degrees
 *   DR-SIF-01: Input data validation including range checks
 *   SR-SIF-01: DO-178C DAL B for safety critical sensor data
 *
 * DAL: B (hazardous failure condition for AoA measurement affecting flight control)
 */

#include <array>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

namespace ap {
namespace sensors {

/**
 * @brief AoA sensor type enumeration
 */
enum class AoASensorType {
    VANE_POTENTIOMETER = 0,     // Traditional potentiometer based vane
    VANE_RVDT = 1,              // RVDT (rotary variable differential transformer)
    VANE_SYNCHRO = 2,           // Synchro resolver based
    DIFFERENTIAL_PRESSURE = 3,  // Differential pressure probe
    SMART_PROBE_5HOLE = 4       // Five hole smart probe
};

/**
 * @brief Calibration transfer function type
 */
enum class CalibrationFunction {
    POLYNOMIAL = 0,              // Polynomial: a0 + a1*v + a2*v^2 + ...
    PIECEWISE_LINEAR = 1,        // Piecewise linear lookup table
    NEURAL_NETWORK = 2,          // Neural network based
    HYBRID_POLYNOMIAL_TABLE = 3  // Polynomial with table corrections
};

/**
 * @brief Production AoA sensor calibration data
 *
 * Contains voltage to angle transfer function coefficients derived from
 * wind tunnel and flight test calibration campaigns per DR-SIF-01.
 */
struct AoAVoltageCalibration {
    // Sensor identification
    uint8_t sensor_id = 0;
    AoASensorType sensor_type = AoASensorType::VANE_POTENTIOMETER;
    std::string serial_number;

    // Voltage input range (sensor excitation voltage dependent)
    float min_voltage_v = 0.0f;           // Minimum valid voltage
    float max_voltage_v = 5.0f;           // Maximum valid voltage
    float excitation_voltage_v = 5.0f;    // Sensor excitation voltage

    // Output angle range
    float min_angle_deg = -30.0f;         // Minimum measurable angle
    float max_angle_deg = 50.0f;          // Maximum measurable angle

    // Polynomial calibration coefficients (voltage to angle)
    // angle_deg = c0 + c1*V + c2*V^2 + c3*V^3 + c4*V^4
    static constexpr size_t MAX_POLYNOMIAL_ORDER = 5;
    std::array<double, MAX_POLYNOMIAL_ORDER> polynomial_coefficients = {0};
    uint8_t polynomial_order = 0;

    // Piecewise linear lookup table (for nonlinear sensors)
    struct LookupPoint {
        float voltage_v;
        float angle_deg;
    };
    static constexpr size_t MAX_LOOKUP_POINTS = 32;
    std::array<LookupPoint, MAX_LOOKUP_POINTS> lookup_table = {};
    uint8_t num_lookup_points = 0;

    // Temperature compensation coefficients
    // The sensor output drifts with temperature due to material expansion
    // angle_corrected = angle_raw - temp_coeff * (T - T_ref)
    float temperature_coefficient_deg_per_c = 0.0f;
    float reference_temperature_c = 20.0f;
    float min_operating_temp_c = -55.0f;
    float max_operating_temp_c = 85.0f;

    // Hysteresis compensation
    float hysteresis_deg = 0.0f;

    // Installation correction factors
    float installation_offset_deg = 0.0f;       // Mechanical mounting offset
    float upwash_correction_factor = 0.0f;      // Aerodynamic upwash correction
    float sideslip_coupling_factor = 0.0f;      // Beta to alpha coupling

    // Calibration metadata
    CalibrationFunction calibration_function = CalibrationFunction::POLYNOMIAL;
    std::chrono::system_clock::time_point calibration_date;
    std::string calibration_certificate_id;
    float calibration_residual_rms_deg = 0.0f;  // RMS error from calibration
    float calibration_max_error_deg = 0.0f;     // Maximum error from calibration
    bool calibration_valid = false;

    // Calibration validity range
    float calibration_min_airspeed_kts = 0.0f;
    float calibration_max_airspeed_kts = 500.0f;
    float calibration_min_altitude_ft = -1000.0f;
    float calibration_max_altitude_ft = 60000.0f;
};

/**
 * @brief AoA voltage to angle converter with calibration
 *
 * Converts raw voltage readings from AoA sensor to calibrated angle values
 * using production calibration data per DO-178C DAL B requirements.
 */
class AoAVoltageConverter {
public:
    /**
     * @brief Construct converter with calibration data
     * @param calibration Production calibration data for the sensor
     */
    explicit AoAVoltageConverter(const AoAVoltageCalibration& calibration);

    /**
     * @brief Convert raw voltage to calibrated angle
     *
     * Applies the calibration transfer function to convert sensor voltage
     * to angle of attack in degrees per FR-SIF-03.
     *
     * @param voltage_v Raw sensor voltage
     * @param temperature_c Sensor temperature for compensation
     * @return Calibrated angle of attack in degrees
     */
    float convertVoltageToAngle(float voltage_v, float temperature_c) const;

    /**
     * @brief Convert angle to expected voltage (inverse function)
     *
     * Used for built in test and verification per SR-SIF-04.
     *
     * @param angle_deg Angle of attack in degrees
     * @param temperature_c Sensor temperature
     * @return Expected sensor voltage
     */
    float convertAngleToVoltage(float angle_deg, float temperature_c) const;

    /**
     * @brief Validate raw voltage reading
     *
     * Checks voltage is within valid sensor range per DR-SIF-01.
     *
     * @param voltage_v Raw sensor voltage
     * @return true if voltage is valid
     */
    bool validateVoltage(float voltage_v) const;

    /**
     * @brief Validate converted angle
     *
     * Checks angle is within physical limits per DR-SIF-01.
     *
     * @param angle_deg Converted angle
     * @return true if angle is valid
     */
    bool validateAngle(float angle_deg) const;

    /**
     * @brief Apply temperature compensation
     *
     * Corrects for temperature induced sensor drift.
     *
     * @param raw_angle_deg Uncorrected angle
     * @param temperature_c Current temperature
     * @return Temperature corrected angle
     */
    float applyTemperatureCompensation(float raw_angle_deg, float temperature_c) const;

    /**
     * @brief Apply installation corrections
     *
     * Applies mounting offset and aerodynamic corrections.
     *
     * @param angle_deg Calibrated angle
     * @param sideslip_deg Current sideslip angle for coupling correction
     * @return Installation corrected angle
     */
    float applyInstallationCorrection(float angle_deg, float sideslip_deg = 0.0f) const;

    /**
     * @brief Get calibration valid status
     * @return true if calibration data is valid
     */
    bool isCalibrationValid() const { return calibration_.calibration_valid; }

    /**
     * @brief Get calibration date
     * @return Calibration date timestamp
     */
    std::chrono::system_clock::time_point getCalibrationDate() const {
        return calibration_.calibration_date;
    }

    /**
     * @brief Check if calibration is expired (older than 1 year)
     * @return true if calibration needs renewal
     */
    bool isCalibrationExpired() const;

    /**
     * @brief Get expected accuracy at given operating point
     * @param angle_deg Current angle
     * @param temperature_c Current temperature
     * @return Expected accuracy in degrees (1 sigma)
     */
    float getExpectedAccuracy(float angle_deg, float temperature_c) const;

private:
    AoAVoltageCalibration calibration_;

    /**
     * @brief Evaluate polynomial transfer function
     * @param voltage_v Input voltage
     * @return Angle from polynomial
     */
    float evaluatePolynomial(float voltage_v) const;

    /**
     * @brief Interpolate lookup table
     * @param voltage_v Input voltage
     * @return Interpolated angle
     */
    float interpolateLookupTable(float voltage_v) const;
};

/**
 * @brief Factory for creating AoA calibration data
 *
 * Provides production calibration data for various sensor types and
 * aircraft installations per certification requirements.
 */
class AoACalibrationFactory {
public:
    /**
     * @brief Load production calibration for potentiometer based vane sensor
     *
     * Returns calibration data representative of typical production AoA vane
     * sensor with RVDT output. Based on wind tunnel calibration data.
     *
     * @param sensor_id Sensor identifier (0 = primary, 1 = secondary)
     * @return Production calibration data
     */
    static AoAVoltageCalibration loadPotentiometerVaneCalibration(uint8_t sensor_id);

    /**
     * @brief Load production calibration for RVDT based vane sensor
     *
     * Returns calibration data for RVDT output vane sensor with
     * higher accuracy characteristics.
     *
     * @param sensor_id Sensor identifier
     * @return Production calibration data
     */
    static AoAVoltageCalibration loadRVDTVaneCalibration(uint8_t sensor_id);

    /**
     * @brief Load production calibration for smart probe
     *
     * Returns calibration data for multi hole differential pressure probe.
     *
     * @param sensor_id Sensor identifier
     * @return Production calibration data
     */
    static AoAVoltageCalibration loadSmartProbeCalibration(uint8_t sensor_id);

    /**
     * @brief Validate loaded calibration data
     *
     * Performs sanity checks on calibration coefficients and metadata
     * to ensure valid production data per DR-SIF-01.
     *
     * @param calibration Calibration data to validate
     * @return true if calibration data is valid
     */
    static bool validateCalibration(const AoAVoltageCalibration& calibration);

    /**
     * @brief Get default failsafe calibration
     *
     * Returns a conservative linear calibration for use when production
     * data is unavailable. Provides degraded but safe operation.
     *
     * @return Default failsafe calibration
     */
    static AoAVoltageCalibration getDefaultFailsafeCalibration();
};

} // namespace sensors
} // namespace ap

#endif // AOA_VOLTAGE_CALIBRATION_H
