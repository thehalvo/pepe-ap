// ARINC 429 Air Data Labels Unit Tests
// Tests for IR-SIF-01 Compliance Implementation

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "arinc429_air_data_labels.h"
#include "arinc_429_interface.h"
#include <chrono>
#include <cmath>

using namespace ap;
using namespace avionics;
using namespace testing;

class ARINC429AirDataLabelsTest : public ::testing::Test {
protected:
    void SetUp() override {
        adapter_ = std::make_unique<ARINC429AirDataAdapter>();
        adapter_->initialize();
    }

    void TearDown() override {
        adapter_->shutdown();
    }

    std::unique_ptr<ARINC429AirDataAdapter> adapter_;
};

// Airspeed Label Definition Tests

TEST(ARINC429AirDataLabelsTest, AirspeedLabelsDefined) {
    EXPECT_EQ(arinc429_air_data_labels::LABEL_COMPUTED_AIRSPEED, 0206);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_IAS, 0206);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_CAS, 0206);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_TRUE_AIRSPEED, 0210);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_TAS, 0210);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_MACH_NUMBER, 0205);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_MACH, 0205);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_MAX_ALLOWABLE_AIRSPEED, 0212);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_VMO, 0212);
}

TEST(ARINC429AirDataLabelsTest, AltitudeLabelsDefined) {
    EXPECT_EQ(arinc429_air_data_labels::LABEL_BARO_CORRECTED_ALTITUDE, 0203);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_BARO_ALT, 0203);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_PRESSURE_ALTITUDE, 0204);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_PRESSURE_ALT, 0204);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_VERTICAL_SPEED, 0165);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_RADIO_HEIGHT, 0164);
}

TEST(ARINC429AirDataLabelsTest, PressureLabelsDefined) {
    EXPECT_EQ(arinc429_air_data_labels::LABEL_TOTAL_PRESSURE, 0203);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_PITOT_PRESSURE, 0203);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_STATIC_PRESSURE, 0204);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_IMPACT_PRESSURE, 0211);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_DYNAMIC_PRESSURE, 0211);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_BARO_CORRECTION, 0235);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_QNH, 0235);
}

TEST(ARINC429AirDataLabelsTest, TemperatureLabelsDefined) {
    EXPECT_EQ(arinc429_air_data_labels::LABEL_TOTAL_AIR_TEMPERATURE, 0213);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_TAT, 0213);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_STATIC_AIR_TEMPERATURE, 0214);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_SAT, 0214);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_OAT, 0214);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_PROBE_TEMPERATURE, 0215);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ISA_DEVIATION, 0216);
}

TEST(ARINC429AirDataLabelsTest, AngleOfAttackLabelsDefined) {
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ANGLE_OF_ATTACK, 0221);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_AOA, 0221);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ANGLE_OF_SIDESLIP, 0222);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_AOS, 0222);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_AOA_RATE, 0223);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_STALL_WARNING_MARGIN, 0224);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ALPHA_FLOOR, 0225);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ALPHA_PROT, 0226);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ALPHA_MAX, 0227);
}

TEST(ARINC429AirDataLabelsTest, StatusLabelsDefined) {
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ADC_SYSTEM_STATUS, 0270);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ADC_DISCRETE_1, 0271);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ADC_DISCRETE_2, 0272);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ADC_MAINTENANCE, 0273);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ADC_FAULT_STATUS, 0274);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_ADC_BIT_STATUS, 0276);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_HEATER_STATUS, 0271);
}

TEST(ARINC429AirDataLabelsTest, FlightEnvelopeLabelsDefined) {
    EXPECT_EQ(arinc429_air_data_labels::LABEL_STALL_SPEED, 0240);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_VS0, 0241);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_VS1, 0242);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_REFERENCE_SPEED, 0243);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_VREF, 0243);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_APPROACH_SPEED, 0244);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_VAPP, 0244);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_FLAP_LIMIT_SPEED, 0245);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_VFE, 0245);
}

TEST(ARINC429AirDataLabelsTest, WindLabelsDefined) {
    EXPECT_EQ(arinc429_air_data_labels::LABEL_WIND_SPEED, 0315);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_WIND_DIRECTION, 0316);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_HEADWIND_COMPONENT, 0317);
    EXPECT_EQ(arinc429_air_data_labels::LABEL_CROSSWIND_COMPONENT, 0320);
}

// Update Rate Tests

TEST(ARINC429AirDataLabelsTest, UpdateRatesDefined) {
    EXPECT_DOUBLE_EQ(arinc429_air_data_labels::AIRSPEED_UPDATE_RATE_HZ, 50.0);
    EXPECT_DOUBLE_EQ(arinc429_air_data_labels::ALTITUDE_UPDATE_RATE_HZ, 50.0);
    EXPECT_DOUBLE_EQ(arinc429_air_data_labels::VERTICAL_SPEED_UPDATE_RATE_HZ, 25.0);
    EXPECT_DOUBLE_EQ(arinc429_air_data_labels::TEMPERATURE_UPDATE_RATE_HZ, 10.0);
    EXPECT_DOUBLE_EQ(arinc429_air_data_labels::AOA_UPDATE_RATE_HZ, 50.0);
    EXPECT_DOUBLE_EQ(arinc429_air_data_labels::STATUS_UPDATE_RATE_HZ, 10.0);
    EXPECT_DOUBLE_EQ(arinc429_air_data_labels::PRESSURE_UPDATE_RATE_HZ, 50.0);
}

// Scaling Factor Tests

TEST(ARINC429ScalingTest, AirspeedScalingFactors) {
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::AIRSPEED_SCALE_KTS, 0.0625);
    EXPECT_NEAR(ARINC429AirDataScaling::MACH_SCALE, 0.000244140625, 1e-12);
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::TAS_SCALE_KTS, 0.125);
}

TEST(ARINC429ScalingTest, AltitudeScalingFactors) {
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::ALTITUDE_SCALE_FT, 0.25);
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::ALTITUDE_FINE_SCALE_FT, 0.0625);
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::PRESSURE_ALTITUDE_SCALE_FT, 1.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::RADIO_ALT_SCALE_FT, 0.125);
}

TEST(ARINC429ScalingTest, VerticalSpeedScalingFactors) {
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::VERTICAL_SPEED_SCALE_FPM, 1.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::INERTIAL_VS_SCALE_FPM, 0.5);
}

TEST(ARINC429ScalingTest, PressureScalingFactors) {
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::STATIC_PRESSURE_SCALE_MB, 0.03125);
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::STATIC_PRESSURE_SCALE_HPA, 0.03125);
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::STATIC_PRESSURE_SCALE_PA, 3.125);
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::BARO_CORRECTION_SCALE_MB, 0.1);
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::BARO_CORRECTION_SCALE_INHG, 0.005);
}

TEST(ARINC429ScalingTest, TemperatureScalingFactors) {
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::TEMPERATURE_SCALE_C, 0.25);
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::TEMPERATURE_FINE_SCALE_C, 0.0625);
    EXPECT_DOUBLE_EQ(ARINC429AirDataScaling::ISA_DEVIATION_SCALE_C, 0.5);
}

TEST(ARINC429ScalingTest, AoAScalingFactors) {
    EXPECT_NEAR(ARINC429AirDataScaling::AOA_SCALE_DEG, 180.0 / (1 << 14), 1e-10);
    EXPECT_NEAR(ARINC429AirDataScaling::AOS_SCALE_DEG, 180.0 / (1 << 14), 1e-10);
    EXPECT_NEAR(ARINC429AirDataScaling::AOA_RATE_SCALE_DPS, 128.0 / (1 << 14), 1e-10);
}

// Validity Requirements Tests

TEST(ARINC429ValidityTest, MaxDataAgeRequirements) {
    EXPECT_EQ(ARINC429AirDataValidityRequirements::MAX_AIRSPEED_AGE_MS, 50u);
    EXPECT_EQ(ARINC429AirDataValidityRequirements::MAX_ALTITUDE_AGE_MS, 50u);
    EXPECT_EQ(ARINC429AirDataValidityRequirements::MAX_VS_AGE_MS, 100u);
    EXPECT_EQ(ARINC429AirDataValidityRequirements::MAX_TEMPERATURE_AGE_MS, 200u);
    EXPECT_EQ(ARINC429AirDataValidityRequirements::MAX_AOA_AGE_MS, 25u);
    EXPECT_EQ(ARINC429AirDataValidityRequirements::MAX_PRESSURE_AGE_MS, 50u);
}

TEST(ARINC429ValidityTest, MinUpdateRateRequirements) {
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MIN_AIRSPEED_RATE_HZ, 40.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MIN_ALTITUDE_RATE_HZ, 40.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MIN_VS_RATE_HZ, 10.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MIN_TEMPERATURE_RATE_HZ, 5.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MIN_AOA_RATE_HZ, 40.0);
}

TEST(ARINC429ValidityTest, RangeValidityLimits) {
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MIN_IAS_KTS, 0.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MAX_IAS_KTS, 500.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MIN_TAS_KTS, 0.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MAX_TAS_KTS, 600.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MIN_MACH, 0.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MAX_MACH, 1.2);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MIN_ALTITUDE_FT, -2000.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MAX_ALTITUDE_FT, 60000.0);
}

TEST(ARINC429ValidityTest, AccuracyRequirements) {
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MAX_AIRSPEED_ERROR_KTS, 3.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MAX_ALTITUDE_ERROR_FT, 50.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MAX_VS_ERROR_FPM, 100.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MAX_TEMPERATURE_ERROR_C, 1.0);
    EXPECT_DOUBLE_EQ(ARINC429AirDataValidityRequirements::MAX_AOA_ERROR_DEG, 0.5);
}

// Utility Function Tests

TEST(ARINC429UtilsTest, IsAirDataLabel) {
    using namespace arinc429_air_data_utils;
    using namespace arinc429_air_data_labels;

    EXPECT_TRUE(isAirDataLabel(LABEL_IAS));
    EXPECT_TRUE(isAirDataLabel(LABEL_BARO_ALT));
    EXPECT_TRUE(isAirDataLabel(LABEL_TAT));
    EXPECT_TRUE(isAirDataLabel(LABEL_AOA));
    EXPECT_TRUE(isAirDataLabel(LABEL_ADC_SYSTEM_STATUS));
}

TEST(ARINC429UtilsTest, IsAirspeedLabel) {
    using namespace arinc429_air_data_utils;
    using namespace arinc429_air_data_labels;

    EXPECT_TRUE(isAirspeedLabel(LABEL_IAS));
    EXPECT_TRUE(isAirspeedLabel(LABEL_TAS));
    EXPECT_TRUE(isAirspeedLabel(LABEL_MACH));
    EXPECT_TRUE(isAirspeedLabel(LABEL_VMO));
    EXPECT_FALSE(isAirspeedLabel(LABEL_BARO_ALT));
}

TEST(ARINC429UtilsTest, IsAltitudeLabel) {
    using namespace arinc429_air_data_utils;
    using namespace arinc429_air_data_labels;

    EXPECT_TRUE(isAltitudeLabel(LABEL_BARO_ALT));
    EXPECT_TRUE(isAltitudeLabel(LABEL_PRESSURE_ALT));
    EXPECT_TRUE(isAltitudeLabel(LABEL_VERTICAL_SPEED));
    EXPECT_TRUE(isAltitudeLabel(LABEL_RADIO_HEIGHT));
    EXPECT_FALSE(isAltitudeLabel(LABEL_IAS));
}

TEST(ARINC429UtilsTest, IsPressureLabel) {
    using namespace arinc429_air_data_utils;
    using namespace arinc429_air_data_labels;

    EXPECT_TRUE(isPressureLabel(LABEL_STATIC_PRESSURE));
    EXPECT_TRUE(isPressureLabel(LABEL_IMPACT_PRESSURE));
    EXPECT_TRUE(isPressureLabel(LABEL_QNH));
    EXPECT_FALSE(isPressureLabel(LABEL_IAS));
}

TEST(ARINC429UtilsTest, IsTemperatureLabel) {
    using namespace arinc429_air_data_utils;
    using namespace arinc429_air_data_labels;

    EXPECT_TRUE(isTemperatureLabel(LABEL_TAT));
    EXPECT_TRUE(isTemperatureLabel(LABEL_SAT));
    EXPECT_TRUE(isTemperatureLabel(LABEL_PROBE_TEMPERATURE));
    EXPECT_TRUE(isTemperatureLabel(LABEL_ISA_DEVIATION));
    EXPECT_FALSE(isTemperatureLabel(LABEL_IAS));
}

TEST(ARINC429UtilsTest, IsAoALabel) {
    using namespace arinc429_air_data_utils;
    using namespace arinc429_air_data_labels;

    EXPECT_TRUE(isAoALabel(LABEL_AOA));
    EXPECT_TRUE(isAoALabel(LABEL_AOS));
    EXPECT_TRUE(isAoALabel(LABEL_AOA_RATE));
    EXPECT_TRUE(isAoALabel(LABEL_STALL_WARNING_MARGIN));
    EXPECT_TRUE(isAoALabel(LABEL_ALPHA_FLOOR));
    EXPECT_FALSE(isAoALabel(LABEL_IAS));
}

TEST(ARINC429UtilsTest, IsCriticalAirDataLabel) {
    using namespace arinc429_air_data_utils;
    using namespace arinc429_air_data_labels;

    EXPECT_TRUE(isCriticalAirDataLabel(LABEL_IAS));
    EXPECT_TRUE(isCriticalAirDataLabel(LABEL_TAS));
    EXPECT_TRUE(isCriticalAirDataLabel(LABEL_MACH));
    EXPECT_TRUE(isCriticalAirDataLabel(LABEL_BARO_ALT));
    EXPECT_TRUE(isCriticalAirDataLabel(LABEL_AOA));
    EXPECT_TRUE(isCriticalAirDataLabel(LABEL_VERTICAL_SPEED));
}

TEST(ARINC429UtilsTest, RecommendedUpdateRates) {
    using namespace arinc429_air_data_utils;
    using namespace arinc429_air_data_labels;

    EXPECT_EQ(getRecommendedUpdateRate(LABEL_IAS), std::chrono::milliseconds(20));
    EXPECT_EQ(getRecommendedUpdateRate(LABEL_BARO_ALT), std::chrono::milliseconds(20));
    EXPECT_EQ(getRecommendedUpdateRate(LABEL_TAT), std::chrono::milliseconds(100));
    EXPECT_EQ(getRecommendedUpdateRate(LABEL_ADC_SYSTEM_STATUS), std::chrono::milliseconds(100));

    EXPECT_DOUBLE_EQ(getRecommendedUpdateRateHz(LABEL_IAS), 50.0);
    EXPECT_DOUBLE_EQ(getRecommendedUpdateRateHz(LABEL_TAT), 10.0);
}

// Data Encoding/Decoding Tests

TEST(ARINC429EncodingTest, AirspeedEncodeDecode) {
    using namespace arinc429_air_data_utils;

    double test_airspeed = 250.0;
    uint32_t encoded = encodeAirspeed(test_airspeed);
    double decoded = decodeAirspeed(encoded);

    EXPECT_NEAR(decoded, test_airspeed, 0.1);
}

TEST(ARINC429EncodingTest, MachEncodeDecode) {
    using namespace arinc429_air_data_utils;

    double test_mach = 0.85;
    uint32_t encoded = encodeMach(test_mach);
    double decoded = decodeMach(encoded);

    EXPECT_NEAR(decoded, test_mach, 0.001);
}

TEST(ARINC429EncodingTest, AltitudeEncodeDecode) {
    using namespace arinc429_air_data_utils;

    double test_altitude = 35000.0;
    uint32_t encoded = encodeAltitude(test_altitude);
    double decoded = decodeAltitude(encoded);

    EXPECT_NEAR(decoded, test_altitude, 1.0);
}

TEST(ARINC429EncodingTest, NegativeAltitudeEncodeDecode) {
    using namespace arinc429_air_data_utils;

    double test_altitude = -500.0;
    uint32_t encoded = encodeAltitude(test_altitude);
    double decoded = decodeAltitude(encoded);

    EXPECT_NEAR(decoded, test_altitude, 1.0);
}

TEST(ARINC429EncodingTest, VerticalSpeedEncodeDecode) {
    using namespace arinc429_air_data_utils;

    double test_vs = 2000.0;
    uint32_t encoded = encodeVerticalSpeed(test_vs);
    double decoded = decodeVerticalSpeed(encoded);

    EXPECT_NEAR(decoded, test_vs, 1.0);
}

TEST(ARINC429EncodingTest, NegativeVerticalSpeedEncodeDecode) {
    using namespace arinc429_air_data_utils;

    double test_vs = -1500.0;
    uint32_t encoded = encodeVerticalSpeed(test_vs);
    double decoded = decodeVerticalSpeed(encoded);

    EXPECT_NEAR(decoded, test_vs, 1.0);
}

TEST(ARINC429EncodingTest, TemperatureEncodeDecode) {
    using namespace arinc429_air_data_utils;

    double test_temp = -45.0;
    uint32_t encoded = encodeTemperature(test_temp);
    double decoded = decodeTemperature(encoded);

    EXPECT_NEAR(decoded, test_temp, 0.5);
}

TEST(ARINC429EncodingTest, AoAEncodeDecode) {
    using namespace arinc429_air_data_utils;

    double test_aoa = 8.5;
    uint32_t encoded = encodeAoA(test_aoa);
    double decoded = decodeAoA(encoded);

    EXPECT_NEAR(decoded, test_aoa, 0.02);
}

TEST(ARINC429EncodingTest, WindSpeedEncodeDecode) {
    using namespace arinc429_air_data_utils;

    double test_wind = 45.0;
    uint32_t encoded = encodeWindSpeed(test_wind);
    double decoded = decodeWindSpeed(encoded);

    EXPECT_NEAR(decoded, test_wind, 0.2);
}

// Validation Tests

TEST(ARINC429ValidationTest, ValidateAirspeed) {
    using namespace arinc429_air_data_utils;

    EXPECT_TRUE(validateAirspeed(250.0, 0.78, 35000.0));
    EXPECT_TRUE(validateAirspeed(0.0, 0.0, 0.0));
    EXPECT_TRUE(validateAirspeed(500.0, 1.2, 40000.0));
    EXPECT_FALSE(validateAirspeed(-10.0, 0.5, 35000.0));
    EXPECT_FALSE(validateAirspeed(600.0, 0.5, 35000.0));
    EXPECT_FALSE(validateAirspeed(250.0, 1.5, 35000.0));
}

TEST(ARINC429ValidationTest, ValidateAltitude) {
    using namespace arinc429_air_data_utils;

    EXPECT_TRUE(validateAltitude(35000.0, 250.0));
    EXPECT_TRUE(validateAltitude(-1000.0, 1013.0));
    EXPECT_TRUE(validateAltitude(60000.0, 100.0));
    EXPECT_FALSE(validateAltitude(-3000.0, 1000.0));
    EXPECT_FALSE(validateAltitude(65000.0, 100.0));
    EXPECT_FALSE(validateAltitude(35000.0, 50.0));
}

TEST(ARINC429ValidationTest, ValidateVerticalSpeed) {
    using namespace arinc429_air_data_utils;

    EXPECT_TRUE(validateVerticalSpeed(2000.0));
    EXPECT_TRUE(validateVerticalSpeed(-3000.0));
    EXPECT_TRUE(validateVerticalSpeed(0.0));
    EXPECT_FALSE(validateVerticalSpeed(15000.0));
    EXPECT_FALSE(validateVerticalSpeed(-15000.0));
}

TEST(ARINC429ValidationTest, ValidateTemperature) {
    using namespace arinc429_air_data_utils;

    EXPECT_TRUE(validateTemperature(-45.0, 35000.0));
    EXPECT_TRUE(validateTemperature(25.0, 0.0));
    EXPECT_TRUE(validateTemperature(-80.0, 45000.0));
    EXPECT_FALSE(validateTemperature(-150.0, 35000.0));
    EXPECT_FALSE(validateTemperature(150.0, 0.0));
}

TEST(ARINC429ValidationTest, ValidateAoA) {
    using namespace arinc429_air_data_utils;

    EXPECT_TRUE(validateAoA(8.0, 250.0));
    EXPECT_TRUE(validateAoA(-5.0, 300.0));
    EXPECT_TRUE(validateAoA(35.0, 100.0));
    EXPECT_FALSE(validateAoA(-25.0, 250.0));
    EXPECT_FALSE(validateAoA(45.0, 250.0));
}

TEST(ARINC429ValidationTest, ValidatePressure) {
    using namespace arinc429_air_data_utils;

    EXPECT_TRUE(validatePressure(1013.25, 50.0));
    EXPECT_TRUE(validatePressure(250.0, 100.0));
    EXPECT_FALSE(validatePressure(50.0, 100.0));
    EXPECT_FALSE(validatePressure(1200.0, 50.0));
    EXPECT_FALSE(validatePressure(500.0, -10.0));
}

// Adapter Tests

TEST_F(ARINC429AirDataLabelsTest, AdapterInitialization) {
    EXPECT_TRUE(adapter_->isInitialized());

    auto status = adapter_->getComplianceStatus();
    EXPECT_FALSE(status.ir_sif_01_compliant);
}

TEST_F(ARINC429AirDataLabelsTest, AdapterADCChannelData) {
    auto ch0 = adapter_->getADCChannelData(0);
    EXPECT_EQ(ch0.channel_id, 0);
    EXPECT_FALSE(ch0.is_valid);

    auto ch1 = adapter_->getADCChannelData(1);
    EXPECT_EQ(ch1.channel_id, 1);
    EXPECT_FALSE(ch1.is_valid);

    auto invalid_ch = adapter_->getADCChannelData(99);
    EXPECT_FALSE(invalid_ch.is_valid);
}

TEST_F(ARINC429AirDataLabelsTest, AdapterAoAChannelData) {
    auto ch0 = adapter_->getAoAChannelData(0);
    EXPECT_EQ(ch0.channel_id, 0);
    EXPECT_FALSE(ch0.is_valid);

    auto invalid_ch = adapter_->getAoAChannelData(99);
    EXPECT_FALSE(invalid_ch.is_valid);
}

TEST_F(ARINC429AirDataLabelsTest, AdapterFusedDataInitiallyInvalid) {
    auto fused = adapter_->getFusedAirData();
    EXPECT_FALSE(fused.air_data_valid);
    EXPECT_FALSE(fused.aoa_valid);
    EXPECT_EQ(fused.num_valid_adc_channels, 0);
    EXPECT_EQ(fused.num_valid_aoa_channels, 0);
}

TEST_F(ARINC429AirDataLabelsTest, AdapterStatisticsReset) {
    EXPECT_EQ(adapter_->getTotalWordsReceived(), 0u);
    adapter_->resetStatistics();
    EXPECT_EQ(adapter_->getTotalWordsReceived(), 0u);
}

TEST_F(ARINC429AirDataLabelsTest, AdapterComplianceReport) {
    std::string report = adapter_->generateComplianceReport();
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("IR-SIF-01"), std::string::npos);
    EXPECT_NE(report.find("ADC Channels"), std::string::npos);
    EXPECT_NE(report.find("AoA Channels"), std::string::npos);
}

// Channel Comparison Tests

TEST(ARINC429ChannelComparisonTest, CompareADCChannels) {
    using namespace arinc429_air_data_utils;

    ARINC429AirDataAdapter::ADCChannelData ch1{};
    ch1.is_valid = true;
    ch1.indicated_airspeed_kts = 250.0;
    ch1.baro_corrected_altitude_ft = 35000.0;

    ARINC429AirDataAdapter::ADCChannelData ch2{};
    ch2.is_valid = true;
    ch2.indicated_airspeed_kts = 252.0;
    ch2.baro_corrected_altitude_ft = 35050.0;

    EXPECT_TRUE(compareADCChannels(ch1, ch2, 5.0, 100.0));
    EXPECT_FALSE(compareADCChannels(ch1, ch2, 1.0, 100.0));
    EXPECT_FALSE(compareADCChannels(ch1, ch2, 5.0, 40.0));

    ch2.is_valid = false;
    EXPECT_FALSE(compareADCChannels(ch1, ch2, 5.0, 100.0));
}

TEST(ARINC429ChannelComparisonTest, CompareAoAChannels) {
    using namespace arinc429_air_data_utils;

    ARINC429AirDataAdapter::AoAChannelData ch1{};
    ch1.is_valid = true;
    ch1.angle_of_attack_deg = 8.0;

    ARINC429AirDataAdapter::AoAChannelData ch2{};
    ch2.is_valid = true;
    ch2.angle_of_attack_deg = 8.5;

    EXPECT_TRUE(compareAoAChannels(ch1, ch2, 1.0));
    EXPECT_FALSE(compareAoAChannels(ch1, ch2, 0.3));

    ch2.is_valid = false;
    EXPECT_FALSE(compareAoAChannels(ch1, ch2, 1.0));
}

// Label Name Lookup Tests

TEST(ARINC429LabelNameTest, AirDataLabelNames) {
    using namespace arinc429_air_data_utils;
    using namespace arinc429_air_data_labels;

    EXPECT_EQ(getAirDataLabelName(LABEL_IAS), "Computed Airspeed (IAS/CAS)");
    EXPECT_EQ(getAirDataLabelName(LABEL_TAS), "True Airspeed");
    EXPECT_EQ(getAirDataLabelName(LABEL_MACH), "Mach Number");
    EXPECT_EQ(getAirDataLabelName(LABEL_BARO_ALT), "Barometric Corrected Altitude");
    EXPECT_EQ(getAirDataLabelName(LABEL_TAT), "Total Air Temperature");
    EXPECT_EQ(getAirDataLabelName(LABEL_AOA), "Angle of Attack");
    EXPECT_EQ(getAirDataLabelName(LABEL_WIND_SPEED), "Wind Speed");
    EXPECT_EQ(getAirDataLabelName(0xFF), "Unknown Label");
}

// Factory Tests

TEST(ARINC429FactoryTest, CreateDualChannel) {
    auto adapter = ARINC429AirDataAdapterFactory::createDualChannel();
    EXPECT_NE(adapter, nullptr);
    EXPECT_EQ(adapter->initialize(), StatusCode::SUCCESS);
    EXPECT_TRUE(adapter->isInitialized());
}

TEST(ARINC429FactoryTest, CreateTripleChannel) {
    auto adapter = ARINC429AirDataAdapterFactory::createTripleChannel();
    EXPECT_NE(adapter, nullptr);
    EXPECT_EQ(adapter->initialize(), StatusCode::SUCCESS);
}

TEST(ARINC429FactoryTest, CreateCustomConfig) {
    ARINC429AirDataAdapter::Config config;
    config.num_adc_channels = 4;
    config.num_aoa_channels = 3;
    config.min_update_rate_hz = 100.0;

    auto adapter = ARINC429AirDataAdapterFactory::create(config);
    EXPECT_NE(adapter, nullptr);
    EXPECT_EQ(adapter->initialize(), StatusCode::SUCCESS);
}

// Octal Value Consistency Tests

TEST(ARINC429OctalConsistencyTest, LabelsUseOctalNotation) {
    using namespace arinc429_air_data_labels;

    EXPECT_EQ(LABEL_BARO_ALT, 131);
    EXPECT_EQ(LABEL_PRESSURE_ALT, 132);
    EXPECT_EQ(LABEL_MACH, 133);
    EXPECT_EQ(LABEL_COMPUTED_AIRSPEED, 134);
    EXPECT_EQ(LABEL_TAS, 136);
    EXPECT_EQ(LABEL_TAT, 139);
    EXPECT_EQ(LABEL_SAT, 140);
}

TEST(ARINC429OctalConsistencyTest, CompareWithINSGPSLabels) {
    EXPECT_EQ(ap::arinc429_ins_labels::INS_BARO_CORRECTED_ALTITUDE,
              ap::arinc429_air_data_labels::LABEL_BARO_CORRECTED_ALTITUDE);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
