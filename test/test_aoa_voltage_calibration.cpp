/**
 * @file test_aoa_voltage_calibration.cpp
 * @brief Unit tests for AoA sensor voltage to angle calibration
 *
 * Tests production level voltage to angle calibration for AoA sensors
 * per DO-178C DAL B requirements.
 *
 * Verifies requirements:
 *   FR-SIF-03: Accept real time data from angle of attack sensors
 *   PR-SIF-06: Maintain attitude estimation accuracy of plus or minus 0.5 degrees
 *   DR-SIF-01: Input data validation including range checks
 *   SR-SIF-01: DO-178C DAL B for safety critical sensor data
 */

#include <gtest/gtest.h>
#include <cmath>
#include "../include/sensors/aoa_voltage_calibration.h"

namespace ap {
namespace sensors {
namespace test {

class AoAVoltageCalibrationTest : public ::testing::Test {
protected:
    void SetUp() override {
    }

    void TearDown() override {
    }
};

// Test factory loading of potentiometer calibration
TEST_F(AoAVoltageCalibrationTest, LoadPotentiometerCalibration) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadPotentiometerVaneCalibration(0);

    EXPECT_EQ(cal.sensor_id, 0);
    EXPECT_EQ(cal.sensor_type, AoASensorType::VANE_POTENTIOMETER);
    EXPECT_TRUE(cal.calibration_valid);
    EXPECT_GT(cal.polynomial_order, 0);
    EXPECT_LE(cal.polynomial_order, AoAVoltageCalibration::MAX_POLYNOMIAL_ORDER);
}

// Test factory loading of RVDT calibration
TEST_F(AoAVoltageCalibrationTest, LoadRVDTCalibration) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadRVDTVaneCalibration(1);

    EXPECT_EQ(cal.sensor_id, 1);
    EXPECT_EQ(cal.sensor_type, AoASensorType::VANE_RVDT);
    EXPECT_TRUE(cal.calibration_valid);
    EXPECT_GT(cal.num_lookup_points, 2);
}

// Test factory loading of smart probe calibration
TEST_F(AoAVoltageCalibrationTest, LoadSmartProbeCalibration) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadSmartProbeCalibration(0);

    EXPECT_EQ(cal.sensor_type, AoASensorType::SMART_PROBE_5HOLE);
    EXPECT_TRUE(cal.calibration_valid);
    EXPECT_LT(cal.calibration_residual_rms_deg, 0.5f);
}

// Test failsafe calibration loading
TEST_F(AoAVoltageCalibrationTest, LoadFailsafeCalibration) {
    AoAVoltageCalibration cal = AoACalibrationFactory::getDefaultFailsafeCalibration();

    EXPECT_TRUE(cal.calibration_valid);
    EXPECT_EQ(cal.polynomial_order, 1);
    EXPECT_EQ(cal.calibration_function, CalibrationFunction::POLYNOMIAL);
}

// Test calibration validation passes for valid data
TEST_F(AoAVoltageCalibrationTest, ValidateCalibrationPasses) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadRVDTVaneCalibration(0);
    EXPECT_TRUE(AoACalibrationFactory::validateCalibration(cal));
}

// Test calibration validation fails for invalid voltage range
TEST_F(AoAVoltageCalibrationTest, ValidateCalibrationFailsInvalidVoltageRange) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadRVDTVaneCalibration(0);
    cal.min_voltage_v = 5.0f;
    cal.max_voltage_v = 0.0f;
    EXPECT_FALSE(AoACalibrationFactory::validateCalibration(cal));
}

// Test calibration validation fails for invalid angle range
TEST_F(AoAVoltageCalibrationTest, ValidateCalibrationFailsInvalidAngleRange) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadRVDTVaneCalibration(0);
    cal.min_angle_deg = 50.0f;
    cal.max_angle_deg = -30.0f;
    EXPECT_FALSE(AoACalibrationFactory::validateCalibration(cal));
}

// Test voltage converter with polynomial calibration
TEST_F(AoAVoltageCalibrationTest, ConvertVoltagePolynomial) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadPotentiometerVaneCalibration(0);
    AoAVoltageConverter converter(cal);

    EXPECT_TRUE(converter.isCalibrationValid());

    float mid_voltage = (cal.min_voltage_v + cal.max_voltage_v) / 2.0f;
    float angle = converter.convertVoltageToAngle(mid_voltage, cal.reference_temperature_c);

    EXPECT_FALSE(std::isnan(angle));
    EXPECT_GE(angle, cal.min_angle_deg);
    EXPECT_LE(angle, cal.max_angle_deg);
}

// Test voltage converter with lookup table calibration
TEST_F(AoAVoltageCalibrationTest, ConvertVoltageLookupTable) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadRVDTVaneCalibration(0);
    AoAVoltageConverter converter(cal);

    float mid_voltage = (cal.min_voltage_v + cal.max_voltage_v) / 2.0f;
    float angle = converter.convertVoltageToAngle(mid_voltage, cal.reference_temperature_c);

    EXPECT_FALSE(std::isnan(angle));
    EXPECT_GE(angle, cal.min_angle_deg - 5.0f);
    EXPECT_LE(angle, cal.max_angle_deg + 5.0f);
}

// Test monotonicity of voltage to angle conversion
TEST_F(AoAVoltageCalibrationTest, MonotonicConversion) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadRVDTVaneCalibration(0);
    AoAVoltageConverter converter(cal);

    float ref_temp = cal.reference_temperature_c;
    float prev_angle = converter.convertVoltageToAngle(cal.min_voltage_v, ref_temp);

    for (float v = cal.min_voltage_v + 0.1f; v <= cal.max_voltage_v; v += 0.1f) {
        float angle = converter.convertVoltageToAngle(v, ref_temp);
        EXPECT_GT(angle, prev_angle) << "Non monotonic at voltage " << v;
        prev_angle = angle;
    }
}

// Test voltage validation
TEST_F(AoAVoltageCalibrationTest, ValidateVoltage) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadPotentiometerVaneCalibration(0);
    AoAVoltageConverter converter(cal);

    EXPECT_TRUE(converter.validateVoltage(cal.min_voltage_v));
    EXPECT_TRUE(converter.validateVoltage(cal.max_voltage_v));
    EXPECT_TRUE(converter.validateVoltage((cal.min_voltage_v + cal.max_voltage_v) / 2.0f));

    EXPECT_FALSE(converter.validateVoltage(cal.min_voltage_v - 1.0f));
    EXPECT_FALSE(converter.validateVoltage(cal.max_voltage_v + 1.0f));
    EXPECT_FALSE(converter.validateVoltage(std::numeric_limits<float>::quiet_NaN()));
    EXPECT_FALSE(converter.validateVoltage(std::numeric_limits<float>::infinity()));
}

// Test angle validation
TEST_F(AoAVoltageCalibrationTest, ValidateAngle) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadPotentiometerVaneCalibration(0);
    AoAVoltageConverter converter(cal);

    EXPECT_TRUE(converter.validateAngle(0.0f));
    EXPECT_TRUE(converter.validateAngle(cal.min_angle_deg));
    EXPECT_TRUE(converter.validateAngle(cal.max_angle_deg));

    EXPECT_FALSE(converter.validateAngle(cal.min_angle_deg - 20.0f));
    EXPECT_FALSE(converter.validateAngle(cal.max_angle_deg + 20.0f));
    EXPECT_FALSE(converter.validateAngle(std::numeric_limits<float>::quiet_NaN()));
}

// Test temperature compensation
TEST_F(AoAVoltageCalibrationTest, TemperatureCompensation) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadPotentiometerVaneCalibration(0);
    AoAVoltageConverter converter(cal);

    float test_voltage = 2.5f;
    float ref_angle = converter.convertVoltageToAngle(test_voltage, cal.reference_temperature_c);

    float cold_angle = converter.convertVoltageToAngle(test_voltage, cal.reference_temperature_c - 30.0f);
    float hot_angle = converter.convertVoltageToAngle(test_voltage, cal.reference_temperature_c + 30.0f);

    float max_temp_error = std::abs(cal.temperature_coefficient_deg_per_c) * 30.0f;
    EXPECT_NEAR(cold_angle, ref_angle, max_temp_error + 0.5f);
    EXPECT_NEAR(hot_angle, ref_angle, max_temp_error + 0.5f);
}

// Test installation correction
TEST_F(AoAVoltageCalibrationTest, InstallationCorrection) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadPotentiometerVaneCalibration(0);
    cal.installation_offset_deg = 1.0f;
    cal.upwash_correction_factor = 0.1f;
    cal.sideslip_coupling_factor = 0.05f;

    AoAVoltageConverter converter(cal);

    float raw_angle = 10.0f;
    float corrected = converter.applyInstallationCorrection(raw_angle, 0.0f);

    float expected = (raw_angle + cal.installation_offset_deg) *
                    (1.0f - cal.upwash_correction_factor);
    EXPECT_NEAR(corrected, expected, 0.01f);

    float corrected_with_sideslip = converter.applyInstallationCorrection(raw_angle, 5.0f);
    EXPECT_NE(corrected_with_sideslip, corrected);
}

// Test inverse conversion (angle to voltage)
TEST_F(AoAVoltageCalibrationTest, InverseConversion) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadRVDTVaneCalibration(0);
    AoAVoltageConverter converter(cal);

    float ref_temp = cal.reference_temperature_c;

    for (float v = cal.min_voltage_v + 0.2f; v <= cal.max_voltage_v - 0.2f; v += 0.5f) {
        float angle = converter.convertVoltageToAngle(v, ref_temp);
        float recovered_voltage = converter.convertAngleToVoltage(angle, ref_temp);

        EXPECT_NEAR(recovered_voltage, v, 0.3f)
            << "Inverse failed at voltage " << v << " angle " << angle;
    }
}

// Test expected accuracy calculation
TEST_F(AoAVoltageCalibrationTest, ExpectedAccuracy) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadRVDTVaneCalibration(0);
    AoAVoltageConverter converter(cal);

    float nominal_accuracy = converter.getExpectedAccuracy(10.0f, cal.reference_temperature_c);
    EXPECT_GE(nominal_accuracy, cal.calibration_residual_rms_deg);
    EXPECT_LT(nominal_accuracy, 2.0f);

    float edge_accuracy = converter.getExpectedAccuracy(cal.max_angle_deg - 2.0f, cal.reference_temperature_c);
    EXPECT_GT(edge_accuracy, nominal_accuracy);

    float cold_accuracy = converter.getExpectedAccuracy(10.0f, -40.0f);
    EXPECT_GT(cold_accuracy, nominal_accuracy);
}

// Test PR-SIF-06 accuracy requirement (plus or minus 0.5 degrees)
TEST_F(AoAVoltageCalibrationTest, AccuracyRequirement_PRSIF06) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadRVDTVaneCalibration(0);

    EXPECT_LE(cal.calibration_residual_rms_deg, 0.5f)
        << "Calibration does not meet PR-SIF-06 accuracy requirement";
}

// Test smart probe meets tighter accuracy
TEST_F(AoAVoltageCalibrationTest, SmartProbeHigherAccuracy) {
    AoAVoltageCalibration pot_cal = AoACalibrationFactory::loadPotentiometerVaneCalibration(0);
    AoAVoltageCalibration smart_cal = AoACalibrationFactory::loadSmartProbeCalibration(0);

    EXPECT_LT(smart_cal.calibration_residual_rms_deg, pot_cal.calibration_residual_rms_deg);
    EXPECT_LT(smart_cal.hysteresis_deg, pot_cal.hysteresis_deg);
}

// Test calibration expiration detection
TEST_F(AoAVoltageCalibrationTest, CalibrationExpiration) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadRVDTVaneCalibration(0);
    AoAVoltageConverter converter(cal);

    EXPECT_FALSE(converter.isCalibrationExpired());

    cal.calibration_date = std::chrono::system_clock::now() - std::chrono::hours(24 * 400);
    AoAVoltageConverter expired_converter(cal);

    EXPECT_TRUE(expired_converter.isCalibrationExpired());
}

// Test out of range voltage returns NaN
TEST_F(AoAVoltageCalibrationTest, OutOfRangeVoltageReturnsNaN) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadPotentiometerVaneCalibration(0);
    AoAVoltageConverter converter(cal);

    float angle = converter.convertVoltageToAngle(-5.0f, cal.reference_temperature_c);
    EXPECT_TRUE(std::isnan(angle));

    angle = converter.convertVoltageToAngle(10.0f, cal.reference_temperature_c);
    EXPECT_TRUE(std::isnan(angle));
}

// Test boundary voltage values
TEST_F(AoAVoltageCalibrationTest, BoundaryVoltageValues) {
    AoAVoltageCalibration cal = AoACalibrationFactory::loadRVDTVaneCalibration(0);
    AoAVoltageConverter converter(cal);

    float min_angle = converter.convertVoltageToAngle(cal.min_voltage_v, cal.reference_temperature_c);
    float max_angle = converter.convertVoltageToAngle(cal.max_voltage_v, cal.reference_temperature_c);

    EXPECT_FALSE(std::isnan(min_angle));
    EXPECT_FALSE(std::isnan(max_angle));
    EXPECT_LT(min_angle, max_angle);
}

// Test multiple sensor IDs have different serial numbers
TEST_F(AoAVoltageCalibrationTest, MultipleSensorsDistinct) {
    AoAVoltageCalibration cal0 = AoACalibrationFactory::loadRVDTVaneCalibration(0);
    AoAVoltageCalibration cal1 = AoACalibrationFactory::loadRVDTVaneCalibration(1);

    EXPECT_NE(cal0.serial_number, cal1.serial_number);
    EXPECT_EQ(cal0.sensor_id, 0);
    EXPECT_EQ(cal1.sensor_id, 1);
}

} // namespace test
} // namespace sensors
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
