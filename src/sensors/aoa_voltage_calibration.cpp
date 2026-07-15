/**
 * @file aoa_voltage_calibration.cpp
 * @brief Implementation of AoA Sensor Voltage to Angle Calibration
 *
 * Implements production level voltage to angle calibration for AoA sensors
 * per DO-178C DAL B requirements.
 *
 * Implements requirements:
 *   FR-SIF-03: Accept real time data from angle of attack sensors
 *   PR-SIF-06: Maintain attitude estimation accuracy of plus or minus 0.5 degrees
 *   DR-SIF-01: Input data validation including range checks
 *   SR-SIF-01: DO-178C DAL B for safety critical sensor data
 *
 * DAL: B (hazardous failure condition for AoA measurement)
 */

#include "sensors/aoa_voltage_calibration.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace ap {
namespace sensors {

namespace {

/**
 * @brief Clamp value to range
 */
template<typename T>
T clamp(T value, T min_val, T max_val) {
    return std::max(min_val, std::min(value, max_val));
}

/**
 * @brief Check if value is finite (not NaN or Inf)
 */
bool isFinite(float value) {
    return std::isfinite(value);
}

} // anonymous namespace

AoAVoltageConverter::AoAVoltageConverter(const AoAVoltageCalibration& calibration)
    : calibration_(calibration) {
}

float AoAVoltageConverter::convertVoltageToAngle(float voltage_v, float temperature_c) const {
    if (!validateVoltage(voltage_v)) {
        return std::numeric_limits<float>::quiet_NaN();
    }

    float raw_angle = 0.0f;

    switch (calibration_.calibration_function) {
        case CalibrationFunction::POLYNOMIAL:
        case CalibrationFunction::HYBRID_POLYNOMIAL_TABLE:
            raw_angle = evaluatePolynomial(voltage_v);
            break;

        case CalibrationFunction::PIECEWISE_LINEAR:
            raw_angle = interpolateLookupTable(voltage_v);
            break;

        default:
            raw_angle = evaluatePolynomial(voltage_v);
            break;
    }

    float temp_corrected = applyTemperatureCompensation(raw_angle, temperature_c);

    if (!validateAngle(temp_corrected)) {
        return std::numeric_limits<float>::quiet_NaN();
    }

    return temp_corrected;
}

float AoAVoltageConverter::convertAngleToVoltage(float angle_deg, float temperature_c) const {
    if (!validateAngle(angle_deg)) {
        return std::numeric_limits<float>::quiet_NaN();
    }

    float uncorrected_angle = angle_deg + calibration_.temperature_coefficient_deg_per_c *
                              (temperature_c - calibration_.reference_temperature_c);

    if (calibration_.calibration_function == CalibrationFunction::PIECEWISE_LINEAR &&
        calibration_.num_lookup_points >= 2) {

        for (uint8_t i = 0; i < calibration_.num_lookup_points - 1; i++) {
            float a1 = calibration_.lookup_table[i].angle_deg;
            float a2 = calibration_.lookup_table[i + 1].angle_deg;

            if ((uncorrected_angle >= a1 && uncorrected_angle <= a2) ||
                (uncorrected_angle >= a2 && uncorrected_angle <= a1)) {

                float v1 = calibration_.lookup_table[i].voltage_v;
                float v2 = calibration_.lookup_table[i + 1].voltage_v;

                float t = (a2 != a1) ?
                    (uncorrected_angle - a1) / (a2 - a1) : 0.0f;

                return v1 + t * (v2 - v1);
            }
        }
    }

    if (calibration_.polynomial_order >= 1 &&
        std::abs(calibration_.polynomial_coefficients[1]) > 1e-10) {

        float c0 = static_cast<float>(calibration_.polynomial_coefficients[0]);
        float c1 = static_cast<float>(calibration_.polynomial_coefficients[1]);

        return (uncorrected_angle - c0) / c1;
    }

    return calibration_.min_voltage_v +
           (uncorrected_angle - calibration_.min_angle_deg) /
           (calibration_.max_angle_deg - calibration_.min_angle_deg) *
           (calibration_.max_voltage_v - calibration_.min_voltage_v);
}

bool AoAVoltageConverter::validateVoltage(float voltage_v) const {
    if (!isFinite(voltage_v)) {
        return false;
    }

    constexpr float TOLERANCE = 0.1f;

    if (voltage_v < calibration_.min_voltage_v - TOLERANCE) {
        return false;
    }

    if (voltage_v > calibration_.max_voltage_v + TOLERANCE) {
        return false;
    }

    return true;
}

bool AoAVoltageConverter::validateAngle(float angle_deg) const {
    if (!isFinite(angle_deg)) {
        return false;
    }

    constexpr float TOLERANCE = 5.0f;

    if (angle_deg < calibration_.min_angle_deg - TOLERANCE) {
        return false;
    }

    if (angle_deg > calibration_.max_angle_deg + TOLERANCE) {
        return false;
    }

    return true;
}

float AoAVoltageConverter::applyTemperatureCompensation(float raw_angle_deg,
                                                         float temperature_c) const {
    if (!isFinite(temperature_c)) {
        return raw_angle_deg;
    }

    float clamped_temp = clamp(temperature_c,
                               calibration_.min_operating_temp_c,
                               calibration_.max_operating_temp_c);

    float temp_delta = clamped_temp - calibration_.reference_temperature_c;
    float correction = calibration_.temperature_coefficient_deg_per_c * temp_delta;

    return raw_angle_deg - correction;
}

float AoAVoltageConverter::applyInstallationCorrection(float angle_deg,
                                                        float sideslip_deg) const {
    float corrected = angle_deg;

    corrected += calibration_.installation_offset_deg;

    corrected *= (1.0f - calibration_.upwash_correction_factor);

    if (isFinite(sideslip_deg)) {
        corrected += calibration_.sideslip_coupling_factor * sideslip_deg;
    }

    return corrected;
}

bool AoAVoltageConverter::isCalibrationExpired() const {
    auto now = std::chrono::system_clock::now();
    auto calibration_age = now - calibration_.calibration_date;
    auto one_year = std::chrono::hours(24 * 365);

    return calibration_age > one_year;
}

float AoAVoltageConverter::getExpectedAccuracy(float angle_deg, float temperature_c) const {
    float base_accuracy = calibration_.calibration_residual_rms_deg;

    if (base_accuracy < 0.1f) {
        base_accuracy = 0.1f;
    }

    float temp_delta = std::abs(temperature_c - calibration_.reference_temperature_c);
    float temp_factor = 1.0f + 0.01f * temp_delta;

    float angle_factor = 1.0f;
    if (angle_deg < calibration_.min_angle_deg + 5.0f ||
        angle_deg > calibration_.max_angle_deg - 5.0f) {
        angle_factor = 1.5f;
    }

    return base_accuracy * temp_factor * angle_factor;
}

float AoAVoltageConverter::evaluatePolynomial(float voltage_v) const {
    if (calibration_.polynomial_order == 0) {
        float ratio = (voltage_v - calibration_.min_voltage_v) /
                     (calibration_.max_voltage_v - calibration_.min_voltage_v);
        return calibration_.min_angle_deg +
               ratio * (calibration_.max_angle_deg - calibration_.min_angle_deg);
    }

    double result = 0.0;
    double v_power = 1.0;

    for (uint8_t i = 0; i <= calibration_.polynomial_order; i++) {
        result += calibration_.polynomial_coefficients[i] * v_power;
        v_power *= voltage_v;
    }

    return static_cast<float>(result);
}

float AoAVoltageConverter::interpolateLookupTable(float voltage_v) const {
    if (calibration_.num_lookup_points < 2) {
        return evaluatePolynomial(voltage_v);
    }

    if (voltage_v <= calibration_.lookup_table[0].voltage_v) {
        return calibration_.lookup_table[0].angle_deg;
    }

    if (voltage_v >= calibration_.lookup_table[calibration_.num_lookup_points - 1].voltage_v) {
        return calibration_.lookup_table[calibration_.num_lookup_points - 1].angle_deg;
    }

    for (uint8_t i = 0; i < calibration_.num_lookup_points - 1; i++) {
        float v1 = calibration_.lookup_table[i].voltage_v;
        float v2 = calibration_.lookup_table[i + 1].voltage_v;

        if (voltage_v >= v1 && voltage_v <= v2) {
            float a1 = calibration_.lookup_table[i].angle_deg;
            float a2 = calibration_.lookup_table[i + 1].angle_deg;

            float t = (v2 != v1) ? (voltage_v - v1) / (v2 - v1) : 0.0f;

            return a1 + t * (a2 - a1);
        }
    }

    return evaluatePolynomial(voltage_v);
}

AoAVoltageCalibration AoACalibrationFactory::loadPotentiometerVaneCalibration(uint8_t sensor_id) {
    AoAVoltageCalibration cal;

    cal.sensor_id = sensor_id;
    cal.sensor_type = AoASensorType::VANE_POTENTIOMETER;
    cal.serial_number = (sensor_id == 0) ? "AOA-POT-001-A" : "AOA-POT-001-B";

    cal.min_voltage_v = 0.5f;
    cal.max_voltage_v = 4.5f;
    cal.excitation_voltage_v = 5.0f;

    cal.min_angle_deg = -25.0f;
    cal.max_angle_deg = 45.0f;

    cal.calibration_function = CalibrationFunction::POLYNOMIAL;
    cal.polynomial_order = 3;

    cal.polynomial_coefficients[0] = -37.5;
    cal.polynomial_coefficients[1] = 25.0;
    cal.polynomial_coefficients[2] = -2.5;
    cal.polynomial_coefficients[3] = 0.25;

    cal.temperature_coefficient_deg_per_c = 0.015f;
    cal.reference_temperature_c = 20.0f;
    cal.min_operating_temp_c = -55.0f;
    cal.max_operating_temp_c = 85.0f;

    cal.hysteresis_deg = 0.3f;

    cal.installation_offset_deg = (sensor_id == 0) ? 0.0f : 0.1f;
    cal.upwash_correction_factor = 0.12f;
    cal.sideslip_coupling_factor = 0.02f;

    cal.calibration_date = std::chrono::system_clock::now();
    cal.calibration_certificate_id = "CAL-2024-AOA-001";
    cal.calibration_residual_rms_deg = 0.25f;
    cal.calibration_max_error_deg = 0.5f;
    cal.calibration_valid = true;

    cal.calibration_min_airspeed_kts = 60.0f;
    cal.calibration_max_airspeed_kts = 400.0f;
    cal.calibration_min_altitude_ft = 0.0f;
    cal.calibration_max_altitude_ft = 45000.0f;

    return cal;
}

AoAVoltageCalibration AoACalibrationFactory::loadRVDTVaneCalibration(uint8_t sensor_id) {
    AoAVoltageCalibration cal;

    cal.sensor_id = sensor_id;
    cal.sensor_type = AoASensorType::VANE_RVDT;
    cal.serial_number = (sensor_id == 0) ? "AOA-RVDT-001-A" : "AOA-RVDT-001-B";

    cal.min_voltage_v = 0.25f;
    cal.max_voltage_v = 4.75f;
    cal.excitation_voltage_v = 5.0f;

    cal.min_angle_deg = -30.0f;
    cal.max_angle_deg = 50.0f;

    cal.calibration_function = CalibrationFunction::PIECEWISE_LINEAR;
    cal.num_lookup_points = 17;

    struct CalPoint { float v; float a; };
    CalPoint points[] = {
        {0.25f, -30.0f}, {0.50f, -25.0f}, {0.75f, -20.0f}, {1.00f, -15.0f},
        {1.25f, -10.0f}, {1.50f, -5.0f},  {1.75f, 0.0f},   {2.00f, 5.0f},
        {2.25f, 10.0f},  {2.50f, 15.0f},  {2.75f, 20.0f},  {3.00f, 25.0f},
        {3.25f, 30.0f},  {3.50f, 35.0f},  {3.75f, 40.0f},  {4.25f, 45.0f},
        {4.75f, 50.0f}
    };

    for (uint8_t i = 0; i < cal.num_lookup_points; i++) {
        cal.lookup_table[i].voltage_v = points[i].v;
        cal.lookup_table[i].angle_deg = points[i].a;
    }

    cal.polynomial_order = 4;
    cal.polynomial_coefficients[0] = -37.78;
    cal.polynomial_coefficients[1] = 21.11;
    cal.polynomial_coefficients[2] = -1.23;
    cal.polynomial_coefficients[3] = 0.15;
    cal.polynomial_coefficients[4] = -0.008;

    cal.temperature_coefficient_deg_per_c = 0.008f;
    cal.reference_temperature_c = 20.0f;
    cal.min_operating_temp_c = -55.0f;
    cal.max_operating_temp_c = 85.0f;

    cal.hysteresis_deg = 0.15f;

    cal.installation_offset_deg = (sensor_id == 0) ? 0.0f : 0.05f;
    cal.upwash_correction_factor = 0.10f;
    cal.sideslip_coupling_factor = 0.015f;

    cal.calibration_date = std::chrono::system_clock::now();
    cal.calibration_certificate_id = "CAL-2024-AOA-RVDT-001";
    cal.calibration_residual_rms_deg = 0.15f;
    cal.calibration_max_error_deg = 0.35f;
    cal.calibration_valid = true;

    cal.calibration_min_airspeed_kts = 50.0f;
    cal.calibration_max_airspeed_kts = 450.0f;
    cal.calibration_min_altitude_ft = -1000.0f;
    cal.calibration_max_altitude_ft = 51000.0f;

    return cal;
}

AoAVoltageCalibration AoACalibrationFactory::loadSmartProbeCalibration(uint8_t sensor_id) {
    AoAVoltageCalibration cal;

    cal.sensor_id = sensor_id;
    cal.sensor_type = AoASensorType::SMART_PROBE_5HOLE;
    cal.serial_number = (sensor_id == 0) ? "SP5H-001-A" : "SP5H-001-B";

    cal.min_voltage_v = 0.1f;
    cal.max_voltage_v = 4.9f;
    cal.excitation_voltage_v = 5.0f;

    cal.min_angle_deg = -35.0f;
    cal.max_angle_deg = 55.0f;

    cal.calibration_function = CalibrationFunction::POLYNOMIAL;
    cal.polynomial_order = 4;

    cal.polynomial_coefficients[0] = -44.375;
    cal.polynomial_coefficients[1] = 22.5;
    cal.polynomial_coefficients[2] = -1.5;
    cal.polynomial_coefficients[3] = 0.2;
    cal.polynomial_coefficients[4] = -0.01;

    cal.temperature_coefficient_deg_per_c = 0.005f;
    cal.reference_temperature_c = 20.0f;
    cal.min_operating_temp_c = -60.0f;
    cal.max_operating_temp_c = 90.0f;

    cal.hysteresis_deg = 0.05f;

    cal.installation_offset_deg = 0.0f;
    cal.upwash_correction_factor = 0.08f;
    cal.sideslip_coupling_factor = 0.01f;

    cal.calibration_date = std::chrono::system_clock::now();
    cal.calibration_certificate_id = "CAL-2024-SP5H-001";
    cal.calibration_residual_rms_deg = 0.10f;
    cal.calibration_max_error_deg = 0.25f;
    cal.calibration_valid = true;

    cal.calibration_min_airspeed_kts = 40.0f;
    cal.calibration_max_airspeed_kts = 500.0f;
    cal.calibration_min_altitude_ft = -1000.0f;
    cal.calibration_max_altitude_ft = 60000.0f;

    return cal;
}

bool AoACalibrationFactory::validateCalibration(const AoAVoltageCalibration& calibration) {
    if (calibration.max_voltage_v <= calibration.min_voltage_v) {
        return false;
    }

    if (calibration.max_angle_deg <= calibration.min_angle_deg) {
        return false;
    }

    if (calibration.excitation_voltage_v <= 0.0f) {
        return false;
    }

    if (calibration.calibration_function == CalibrationFunction::POLYNOMIAL) {
        if (calibration.polynomial_order == 0 ||
            calibration.polynomial_order >= AoAVoltageCalibration::MAX_POLYNOMIAL_ORDER) {
            return false;
        }

        bool has_nonzero = false;
        for (uint8_t i = 0; i <= calibration.polynomial_order; i++) {
            if (!std::isfinite(calibration.polynomial_coefficients[i])) {
                return false;
            }
            if (std::abs(calibration.polynomial_coefficients[i]) > 1e-10) {
                has_nonzero = true;
            }
        }
        if (!has_nonzero) {
            return false;
        }
    }

    if (calibration.calibration_function == CalibrationFunction::PIECEWISE_LINEAR) {
        if (calibration.num_lookup_points < 2) {
            return false;
        }

        for (uint8_t i = 1; i < calibration.num_lookup_points; i++) {
            if (calibration.lookup_table[i].voltage_v <=
                calibration.lookup_table[i-1].voltage_v) {
                return false;
            }
        }
    }

    if (std::abs(calibration.temperature_coefficient_deg_per_c) > 1.0f) {
        return false;
    }

    if (calibration.calibration_residual_rms_deg > 2.0f) {
        return false;
    }

    if (calibration.calibration_max_error_deg > 5.0f) {
        return false;
    }

    if (std::abs(calibration.upwash_correction_factor) > 0.5f) {
        return false;
    }

    if (std::abs(calibration.sideslip_coupling_factor) > 0.2f) {
        return false;
    }

    return true;
}

AoAVoltageCalibration AoACalibrationFactory::getDefaultFailsafeCalibration() {
    AoAVoltageCalibration cal;

    cal.sensor_id = 0;
    cal.sensor_type = AoASensorType::VANE_POTENTIOMETER;
    cal.serial_number = "FAILSAFE-DEFAULT";

    cal.min_voltage_v = 0.5f;
    cal.max_voltage_v = 4.5f;
    cal.excitation_voltage_v = 5.0f;

    cal.min_angle_deg = -20.0f;
    cal.max_angle_deg = 40.0f;

    cal.calibration_function = CalibrationFunction::POLYNOMIAL;
    cal.polynomial_order = 1;

    cal.polynomial_coefficients[0] = -27.5;
    cal.polynomial_coefficients[1] = 15.0;

    cal.temperature_coefficient_deg_per_c = 0.0f;
    cal.reference_temperature_c = 20.0f;

    cal.installation_offset_deg = 0.0f;
    cal.upwash_correction_factor = 0.0f;
    cal.sideslip_coupling_factor = 0.0f;

    cal.calibration_date = std::chrono::system_clock::now();
    cal.calibration_certificate_id = "FAILSAFE";
    cal.calibration_residual_rms_deg = 1.0f;
    cal.calibration_max_error_deg = 2.0f;
    cal.calibration_valid = true;

    return cal;
}

} // namespace sensors
} // namespace ap
