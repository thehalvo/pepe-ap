// ARINC 429 INS/GPS Labels Unit Tests
// Tests for IR-SIF-02 Compliance Implementation

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "arinc429_ins_gps_labels.h"
#include "arinc_429_interface.h"
#include <chrono>
#include <cmath>
#include <limits>

using namespace ap;
using namespace avionics;
using namespace testing;

class ARINC429INSGPSLabelsTest : public ::testing::Test {
protected:
    void SetUp() override {
        adapter_ = std::make_unique<ARINC429INSGPSAdapter>();
        adapter_->initialize();
    }

    void TearDown() override {
        adapter_->shutdown();
    }

    std::unique_ptr<ARINC429INSGPSAdapter> adapter_;
};

// INS Label Definition Tests

TEST(ARINC429INSLabelsTest, PositionLabelsDefined) {
    EXPECT_EQ(arinc429_ins_labels::INS_PRESENT_POSITION_LAT_COARSE, 0310);
    EXPECT_EQ(arinc429_ins_labels::INS_PRESENT_POSITION_LAT_FINE, 0120);
    EXPECT_EQ(arinc429_ins_labels::INS_PRESENT_POSITION_LON_COARSE, 0311);
    EXPECT_EQ(arinc429_ins_labels::INS_PRESENT_POSITION_LON_FINE, 0121);
    EXPECT_EQ(arinc429_ins_labels::INS_ALTITUDE_ABOVE_MSL, 0312);
}

TEST(ARINC429INSLabelsTest, VelocityLabelsDefined) {
    EXPECT_EQ(arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY, 0366);
    EXPECT_EQ(arinc429_ins_labels::INS_EAST_WEST_VELOCITY, 0367);
    EXPECT_EQ(arinc429_ins_labels::INS_VERTICAL_VELOCITY, 0370);
    EXPECT_EQ(arinc429_ins_labels::INS_ALTITUDE_RATE, 0313);
}

TEST(ARINC429INSLabelsTest, AttitudeLabelsDefined) {
    EXPECT_EQ(arinc429_ins_labels::INS_PITCH_ANGLE, 0324);
    EXPECT_EQ(arinc429_ins_labels::INS_ROLL_ANGLE, 0325);
    EXPECT_EQ(arinc429_ins_labels::INS_TRUE_HEADING, 0314);
    EXPECT_EQ(arinc429_ins_labels::INS_MAGNETIC_HEADING, 0320);
}

TEST(ARINC429INSLabelsTest, BodyRateLabelsDefined) {
    EXPECT_EQ(arinc429_ins_labels::INS_BODY_PITCH_RATE, 0326);
    EXPECT_EQ(arinc429_ins_labels::INS_BODY_ROLL_RATE, 0327);
    EXPECT_EQ(arinc429_ins_labels::INS_BODY_YAW_RATE, 0330);
}

TEST(ARINC429INSLabelsTest, AccelerationLabelsDefined) {
    EXPECT_EQ(arinc429_ins_labels::INS_BODY_LONGITUDINAL_ACCEL, 0331);
    EXPECT_EQ(arinc429_ins_labels::INS_BODY_LATERAL_ACCEL, 0332);
    EXPECT_EQ(arinc429_ins_labels::INS_BODY_NORMAL_ACCEL, 0333);
}

TEST(ARINC429INSLabelsTest, StatusLabelsDefined) {
    EXPECT_EQ(arinc429_ins_labels::INS_SYSTEM_STATUS, 0270);
    EXPECT_EQ(arinc429_ins_labels::INS_ALIGNMENT_STATUS, 0271);
    EXPECT_EQ(arinc429_ins_labels::INS_MODE_STATUS, 0272);
    EXPECT_EQ(arinc429_ins_labels::INS_BIT_STATUS, 0276);
}

// GPS Label Definition Tests

TEST(ARINC429GPSLabelsTest, PositionLabelsDefined) {
    EXPECT_EQ(arinc429_gps_labels::GPS_LATITUDE_COARSE, 0110);
    EXPECT_EQ(arinc429_gps_labels::GPS_LATITUDE_FINE, 0111);
    EXPECT_EQ(arinc429_gps_labels::GPS_LONGITUDE_COARSE, 0112);
    EXPECT_EQ(arinc429_gps_labels::GPS_LONGITUDE_FINE, 0113);
    EXPECT_EQ(arinc429_gps_labels::GPS_ALTITUDE_MSL, 0370);
    EXPECT_EQ(arinc429_gps_labels::GPS_ALTITUDE_HAE, 076);
}

TEST(ARINC429GPSLabelsTest, VelocityLabelsDefined) {
    EXPECT_EQ(arinc429_gps_labels::GPS_GROUND_SPEED, 0312);
    EXPECT_EQ(arinc429_gps_labels::GPS_TRACK_ANGLE_TRUE, 0313);
    EXPECT_EQ(arinc429_gps_labels::GPS_VERTICAL_VELOCITY, 0165);
    EXPECT_EQ(arinc429_gps_labels::GPS_NORTH_VELOCITY, 0174);
    EXPECT_EQ(arinc429_gps_labels::GPS_EAST_VELOCITY, 0175);
    EXPECT_EQ(arinc429_gps_labels::GPS_DOWN_VELOCITY, 0176);
}

TEST(ARINC429GPSLabelsTest, QualityLabelsDefined) {
    EXPECT_EQ(arinc429_gps_labels::GPS_HDOP, 0377);
    EXPECT_EQ(arinc429_gps_labels::GPS_VDOP, 0374);
    EXPECT_EQ(arinc429_gps_labels::GPS_PDOP, 0375);
    EXPECT_EQ(arinc429_gps_labels::GPS_HPL, 0136);
    EXPECT_EQ(arinc429_gps_labels::GPS_VPL, 0137);
    EXPECT_EQ(arinc429_gps_labels::GPS_HORIZONTAL_FOM, 0101);
}

TEST(ARINC429GPSLabelsTest, SatelliteLabelsDefined) {
    EXPECT_EQ(arinc429_gps_labels::GPS_SATELLITES_IN_VIEW, 0273);
    EXPECT_EQ(arinc429_gps_labels::GPS_SATELLITES_USED, 0274);
    EXPECT_EQ(arinc429_gps_labels::GPS_SATELLITE_ID_1_4, 0260);
    EXPECT_EQ(arinc429_gps_labels::GPS_SATELLITE_ID_5_8, 0261);
}

TEST(ARINC429GPSLabelsTest, StatusLabelsDefined) {
    EXPECT_EQ(arinc429_gps_labels::GPS_SENSOR_STATUS, 0270);
    EXPECT_EQ(arinc429_gps_labels::GPS_RECEIVER_STATUS, 0271);
    EXPECT_EQ(arinc429_gps_labels::GPS_FIX_TYPE, 0272);
    EXPECT_EQ(arinc429_gps_labels::GPS_RAIM_STATUS, 0275);
    EXPECT_EQ(arinc429_gps_labels::GPS_INTEGRITY_STATUS, 0276);
}

// Integrated Navigation Labels Tests

TEST(ARINC429IntegratedLabelsTest, HybridPositionLabelsDefined) {
    EXPECT_EQ(arinc429_ins_gps_integrated_labels::HYBRID_LATITUDE, 0310);
    EXPECT_EQ(arinc429_ins_gps_integrated_labels::HYBRID_LONGITUDE, 0311);
    EXPECT_EQ(arinc429_ins_gps_integrated_labels::HYBRID_ALTITUDE, 0312);
}

TEST(ARINC429IntegratedLabelsTest, IntegrationStatusLabelsDefined) {
    EXPECT_EQ(arinc429_ins_gps_integrated_labels::INTEGRATION_MODE, 0360);
    EXPECT_EQ(arinc429_ins_gps_integrated_labels::FILTER_INNOVATION, 0361);
    EXPECT_EQ(arinc429_ins_gps_integrated_labels::POSITION_ERROR_ESTIMATE, 0362);
    EXPECT_EQ(arinc429_ins_gps_integrated_labels::INTEGRATION_STATUS, 0365);
}

// Scaling Factor Tests

TEST(ARINC429ScalingTest, PositionScalingFactors) {
    EXPECT_NEAR(ARINC429INSGPSScaling::LATITUDE_SCALE_DEG, 180.0 / (1 << 20), 1e-10);
    EXPECT_NEAR(ARINC429INSGPSScaling::LONGITUDE_SCALE_DEG, 180.0 / (1 << 20), 1e-10);
    EXPECT_DOUBLE_EQ(ARINC429INSGPSScaling::ALTITUDE_SCALE_FT, 0.125);
}

TEST(ARINC429ScalingTest, VelocityScalingFactors) {
    EXPECT_DOUBLE_EQ(ARINC429INSGPSScaling::GROUND_SPEED_SCALE_KTS, 0.125);
    EXPECT_DOUBLE_EQ(ARINC429INSGPSScaling::VERTICAL_SPEED_SCALE_FPM, 1.0);
}

TEST(ARINC429ScalingTest, AttitudeScalingFactors) {
    EXPECT_NEAR(ARINC429INSGPSScaling::PITCH_SCALE_DEG, 180.0 / (1 << 14), 1e-10);
    EXPECT_NEAR(ARINC429INSGPSScaling::ROLL_SCALE_DEG, 180.0 / (1 << 14), 1e-10);
    EXPECT_NEAR(ARINC429INSGPSScaling::HEADING_SCALE_DEG, 180.0 / (1 << 14), 1e-10);
}

// Validity Requirements Tests

TEST(ARINC429ValidityTest, MaxDataAgeRequirements) {
    EXPECT_EQ(ARINC429INSGPSValidityRequirements::MAX_POSITION_AGE_MS, 100u);
    EXPECT_EQ(ARINC429INSGPSValidityRequirements::MAX_VELOCITY_AGE_MS, 50u);
    EXPECT_EQ(ARINC429INSGPSValidityRequirements::MAX_ATTITUDE_AGE_MS, 25u);
    EXPECT_EQ(ARINC429INSGPSValidityRequirements::MAX_RATE_AGE_MS, 20u);
}

TEST(ARINC429ValidityTest, MinUpdateRateRequirements) {
    EXPECT_DOUBLE_EQ(ARINC429INSGPSValidityRequirements::MIN_POSITION_RATE_HZ, 10.0);
    EXPECT_DOUBLE_EQ(ARINC429INSGPSValidityRequirements::MIN_VELOCITY_RATE_HZ, 25.0);
    EXPECT_DOUBLE_EQ(ARINC429INSGPSValidityRequirements::MIN_ATTITUDE_RATE_HZ, 50.0);
}

TEST(ARINC429ValidityTest, RangeValidityRequirements) {
    EXPECT_DOUBLE_EQ(ARINC429INSGPSValidityRequirements::MIN_LATITUDE_DEG, -90.0);
    EXPECT_DOUBLE_EQ(ARINC429INSGPSValidityRequirements::MAX_LATITUDE_DEG, 90.0);
    EXPECT_DOUBLE_EQ(ARINC429INSGPSValidityRequirements::MIN_LONGITUDE_DEG, -180.0);
    EXPECT_DOUBLE_EQ(ARINC429INSGPSValidityRequirements::MAX_LONGITUDE_DEG, 180.0);
}

TEST(ARINC429ValidityTest, AccuracyRequirements) {
    EXPECT_DOUBLE_EQ(ARINC429INSGPSValidityRequirements::MAX_HORIZONTAL_POSITION_ERROR_M, 10.0);
    EXPECT_DOUBLE_EQ(ARINC429INSGPSValidityRequirements::MAX_ATTITUDE_ERROR_DEG, 0.5);
    EXPECT_DOUBLE_EQ(ARINC429INSGPSValidityRequirements::MAX_HEADING_ERROR_DEG, 1.0);
}

// ARINC429INSWord Tests

TEST(ARINC429INSWordTest, LatitudeEncodeDecode) {
    ARINC429INSWord word;

    word.setLatitudeDeg(45.0);
    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    double decoded = word.getLatitudeDeg();
    EXPECT_NEAR(decoded, 45.0, 0.001);

    word.setLatitudeDeg(-30.5);
    decoded = word.getLatitudeDeg();
    EXPECT_NEAR(decoded, -30.5, 0.001);

    word.setLatitudeDeg(0.0);
    decoded = word.getLatitudeDeg();
    EXPECT_NEAR(decoded, 0.0, 0.001);
}

TEST(ARINC429INSWordTest, LongitudeEncodeDecode) {
    ARINC429INSWord word;

    word.setLongitudeDeg(122.5);
    double decoded = word.getLongitudeDeg();
    EXPECT_NEAR(decoded, 122.5, 0.001);

    word.setLongitudeDeg(-75.25);
    decoded = word.getLongitudeDeg();
    EXPECT_NEAR(decoded, -75.25, 0.001);
}

TEST(ARINC429INSWordTest, AltitudeEncodeDecode) {
    ARINC429INSWord word;

    word.setAltitudeFt(35000.0);
    double decoded = word.getAltitudeFt();
    EXPECT_NEAR(decoded, 35000.0, 1.0);

    word.setAltitudeFt(0.0);
    decoded = word.getAltitudeFt();
    EXPECT_NEAR(decoded, 0.0, 0.5);
}

TEST(ARINC429INSWordTest, AttitudeEncodeDecode) {
    ARINC429INSWord word;

    word.setPitchDeg(15.0);
    EXPECT_NEAR(word.getPitchDeg(), 15.0, 0.1);

    word.setRollDeg(-30.0);
    EXPECT_NEAR(word.getRollDeg(), -30.0, 0.1);

    word.setHeadingDeg(270.0);
    EXPECT_NEAR(word.getHeadingDeg(), 270.0, 0.1);
}

TEST(ARINC429INSWordTest, BodyRateEncodeDecode) {
    ARINC429INSWord word;

    word.setBodyRateDps(5.0);
    EXPECT_NEAR(word.getBodyPitchRateDps(), 5.0, 0.1);

    word.setBodyRateDps(-10.0);
    EXPECT_NEAR(word.getBodyPitchRateDps(), -10.0, 0.1);
}

TEST(ARINC429INSWordTest, AccelerationEncodeDecode) {
    ARINC429INSWord word;

    for (const double acceleration_g : {1.0, -0.5, 0.0}) {
        word.setAccelerationG(acceleration_g);
        EXPECT_NEAR(word.getAccelerationG(2), acceleration_g, 0.0003);
        EXPECT_NEAR(
            arinc429_ins_gps_utils::decodeAcceleration(
                arinc429_ins_gps_utils::encodeAcceleration(acceleration_g)),
            acceleration_g, 0.0003);
    }

    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    word.setAccelerationG(std::numeric_limits<double>::quiet_NaN());
    EXPECT_EQ(word.getSSM(), static_cast<uint8_t>(ARINC429SSM::FAILURE_WARNING));
    EXPECT_EQ(word.getData(), ARINC429INSGPSScaling::ACCEL_SIGN_BIT);
    EXPECT_EQ(
        arinc429_ins_gps_utils::encodeAcceleration(
            std::numeric_limits<double>::quiet_NaN()),
        ARINC429INSGPSScaling::ACCEL_SIGN_BIT);
}

TEST(ARINC429INSWordTest, AccelerationUsesTheSignedNineteenBitDataField) {
    ARINC429INSWord word;
    word.setData(0x7FFFFU);
    EXPECT_EQ(word.getData(), 0x7FFFFU);

    word.setData(ARINC429INSGPSScaling::ACCEL_SIGN_BIT);
    EXPECT_NEAR(
        word.getAccelerationG(2),
        -262144.0 * ARINC429INSGPSScaling::ACCEL_SCALE_G,
        1.0e-12);
}

// ARINC429GPSWord Tests

TEST(ARINC429GPSWordTest, PositionEncodeDecode) {
    ARINC429GPSWord word;

    word.setGPSLatitudeDeg(37.7749);
    EXPECT_NEAR(word.getGPSLatitudeDeg(), 37.7749, 0.001);

    word.setGPSLongitudeDeg(-122.4194);
    EXPECT_NEAR(word.getGPSLongitudeDeg(), -122.4194, 0.001);

    word.setGPSAltitudeFt(1000.0);
    EXPECT_NEAR(word.getGPSAltitudeFt(), 1000.0, 1.0);
}

TEST(ARINC429GPSWordTest, DOPEncodeDecode) {
    ARINC429GPSWord word;

    word.setHDOP(1.5);
    EXPECT_NEAR(word.getHDOP(), 1.5, 0.2);

    word.setVDOP(2.0);
    EXPECT_NEAR(word.getVDOP(), 2.0, 0.2);
}

TEST(ARINC429GPSWordTest, SatelliteCountEncodeDecode) {
    ARINC429GPSWord word;

    word.setSatelliteCount(12, 8);
    EXPECT_EQ(word.getSatellitesInView(), 12);
    EXPECT_EQ(word.getSatellitesUsed(), 8);
}

TEST(ARINC429GPSWordTest, FixTypeEncodeDecode) {
    ARINC429GPSWord word;

    word.setFixType(ARINC429GPSWord::GPSFixType::FIX_3D);
    EXPECT_EQ(word.getFixType(), ARINC429GPSWord::GPSFixType::FIX_3D);

    word.setFixType(ARINC429GPSWord::GPSFixType::DGPS_3D);
    EXPECT_EQ(word.getFixType(), ARINC429GPSWord::GPSFixType::DGPS_3D);

    word.setFixType(ARINC429GPSWord::GPSFixType::RTK_FIXED);
    EXPECT_EQ(word.getFixType(), ARINC429GPSWord::GPSFixType::RTK_FIXED);
}

// Utility Function Tests

TEST(ARINC429UtilsTest, IsINSLabel) {
    EXPECT_TRUE(arinc429_ins_gps_utils::isINSLabel(arinc429_ins_labels::INS_PITCH_ANGLE));
    EXPECT_TRUE(arinc429_ins_gps_utils::isINSLabel(arinc429_ins_labels::INS_PRESENT_POSITION_LAT_COARSE));
    EXPECT_TRUE(arinc429_ins_gps_utils::isINSLabel(arinc429_ins_labels::INS_BODY_PITCH_RATE));
    EXPECT_FALSE(arinc429_ins_gps_utils::isINSLabel(arinc429_gps_labels::GPS_LATITUDE_COARSE));
}

TEST(ARINC429UtilsTest, IsGPSLabel) {
    EXPECT_TRUE(arinc429_ins_gps_utils::isGPSLabel(arinc429_gps_labels::GPS_LATITUDE_COARSE));
    EXPECT_TRUE(arinc429_ins_gps_utils::isGPSLabel(arinc429_gps_labels::GPS_HDOP));
    EXPECT_TRUE(arinc429_ins_gps_utils::isGPSLabel(arinc429_gps_labels::GPS_RAIM_STATUS));
    EXPECT_FALSE(arinc429_ins_gps_utils::isGPSLabel(arinc429_ins_labels::INS_PITCH_ANGLE));
}

TEST(ARINC429UtilsTest, IsPositionLabel) {
    EXPECT_TRUE(arinc429_ins_gps_utils::isPositionLabel(arinc429_ins_labels::INS_PRESENT_POSITION_LAT_COARSE));
    EXPECT_TRUE(arinc429_ins_gps_utils::isPositionLabel(arinc429_gps_labels::GPS_LATITUDE_COARSE));
    EXPECT_FALSE(arinc429_ins_gps_utils::isPositionLabel(arinc429_ins_labels::INS_BODY_PITCH_RATE));
}

TEST(ARINC429UtilsTest, IsAttitudeLabel) {
    EXPECT_TRUE(arinc429_ins_gps_utils::isAttitudeLabel(arinc429_ins_labels::INS_PITCH_ANGLE));
    EXPECT_TRUE(arinc429_ins_gps_utils::isAttitudeLabel(arinc429_ins_labels::INS_ROLL_ANGLE));
    EXPECT_TRUE(arinc429_ins_gps_utils::isAttitudeLabel(arinc429_ins_labels::INS_TRUE_HEADING));
    EXPECT_FALSE(arinc429_ins_gps_utils::isAttitudeLabel(arinc429_ins_labels::INS_BODY_PITCH_RATE));
}

TEST(ARINC429UtilsTest, IsRateLabel) {
    EXPECT_TRUE(arinc429_ins_gps_utils::isRateLabel(arinc429_ins_labels::INS_BODY_PITCH_RATE));
    EXPECT_TRUE(arinc429_ins_gps_utils::isRateLabel(arinc429_ins_labels::INS_BODY_ROLL_RATE));
    EXPECT_TRUE(arinc429_ins_gps_utils::isRateLabel(arinc429_ins_labels::INS_BODY_YAW_RATE));
    EXPECT_FALSE(arinc429_ins_gps_utils::isRateLabel(arinc429_ins_labels::INS_PITCH_ANGLE));
}

TEST(ARINC429UtilsTest, IsCriticalLabel) {
    EXPECT_TRUE(arinc429_ins_gps_utils::isCriticalINSLabel(arinc429_ins_labels::INS_PITCH_ANGLE));
    EXPECT_TRUE(arinc429_ins_gps_utils::isCriticalINSLabel(arinc429_ins_labels::INS_PRESENT_POSITION_LAT_COARSE));
    EXPECT_TRUE(arinc429_ins_gps_utils::isCriticalGPSLabel(arinc429_gps_labels::GPS_HPL));
    EXPECT_TRUE(arinc429_ins_gps_utils::isCriticalGPSLabel(arinc429_gps_labels::GPS_RAIM_STATUS));
}

TEST(ARINC429UtilsTest, GetRecommendedUpdateRate) {
    auto rate_rate = arinc429_ins_gps_utils::getRecommendedUpdateRate(arinc429_ins_labels::INS_BODY_PITCH_RATE);
    EXPECT_EQ(rate_rate.count(), 20);

    auto attitude_rate = arinc429_ins_gps_utils::getRecommendedUpdateRate(arinc429_ins_labels::INS_PITCH_ANGLE);
    EXPECT_EQ(attitude_rate.count(), 20);

    auto gps_position_rate = arinc429_ins_gps_utils::getRecommendedUpdateRate(arinc429_gps_labels::GPS_LATITUDE_COARSE);
    EXPECT_EQ(gps_position_rate.count(), 100);
}

TEST(ARINC429UtilsTest, GetRecommendedUpdateRateHz) {
    double rate_hz = arinc429_ins_gps_utils::getRecommendedUpdateRateHz(arinc429_ins_labels::INS_BODY_PITCH_RATE);
    EXPECT_DOUBLE_EQ(rate_hz, 50.0);

    double attitude_hz = arinc429_ins_gps_utils::getRecommendedUpdateRateHz(arinc429_ins_labels::INS_PITCH_ANGLE);
    EXPECT_DOUBLE_EQ(attitude_hz, 50.0);

    double gps_position_hz = arinc429_ins_gps_utils::getRecommendedUpdateRateHz(arinc429_gps_labels::GPS_LATITUDE_COARSE);
    EXPECT_DOUBLE_EQ(gps_position_hz, 10.0);
}

// Validation Utility Tests

TEST(ARINC429ValidationTest, ValidateINSPosition) {
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSPosition(45.0, -122.0, 35000.0));
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSPosition(0.0, 0.0, 0.0));
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSPosition(-90.0, -180.0, -1000.0));
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSPosition(90.0, 180.0, 60000.0));

    EXPECT_FALSE(arinc429_ins_gps_utils::validateINSPosition(91.0, 0.0, 0.0));
    EXPECT_FALSE(arinc429_ins_gps_utils::validateINSPosition(0.0, 181.0, 0.0));
    EXPECT_FALSE(arinc429_ins_gps_utils::validateINSPosition(0.0, 0.0, 150000.0));
}

TEST(ARINC429ValidationTest, ValidateINSVelocity) {
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSVelocity(250.0, 0.0));
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSVelocity(0.0, -2000.0));
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSVelocity(500.0, 6000.0));

    EXPECT_FALSE(arinc429_ins_gps_utils::validateINSVelocity(700.0, 0.0));
    EXPECT_FALSE(arinc429_ins_gps_utils::validateINSVelocity(250.0, 15000.0));
}

TEST(ARINC429ValidationTest, ValidateINSAttitude) {
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSAttitude(15.0, 30.0, 180.0));
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSAttitude(-45.0, -90.0, 0.0));
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSAttitude(0.0, 0.0, 359.9));

    EXPECT_FALSE(arinc429_ins_gps_utils::validateINSAttitude(91.0, 0.0, 0.0));
    EXPECT_FALSE(arinc429_ins_gps_utils::validateINSAttitude(0.0, 181.0, 0.0));
    EXPECT_FALSE(arinc429_ins_gps_utils::validateINSAttitude(0.0, 0.0, 360.0));
}

TEST(ARINC429ValidationTest, ValidateINSRates) {
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSRates(5.0, 5.0, 5.0));
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSRates(100.0, -100.0, 50.0));
    EXPECT_TRUE(arinc429_ins_gps_utils::validateINSRates(180.0, 180.0, 180.0));

    EXPECT_FALSE(arinc429_ins_gps_utils::validateINSRates(200.0, 0.0, 0.0));
}

TEST(ARINC429ValidationTest, ValidateGPSQuality) {
    EXPECT_TRUE(arinc429_ins_gps_utils::validateGPSQuality(1.5, 2.0, 8));
    EXPECT_TRUE(arinc429_ins_gps_utils::validateGPSQuality(5.0, 5.0, 6));
    EXPECT_TRUE(arinc429_ins_gps_utils::validateGPSQuality(9.9, 9.9, 4));

    EXPECT_FALSE(arinc429_ins_gps_utils::validateGPSQuality(11.0, 2.0, 8));
    EXPECT_FALSE(arinc429_ins_gps_utils::validateGPSQuality(2.0, 11.0, 8));
    EXPECT_FALSE(arinc429_ins_gps_utils::validateGPSQuality(2.0, 2.0, 3));
}

// Label Name Lookup Tests

TEST(ARINC429LabelNameTest, INSLabelNames) {
    EXPECT_EQ(arinc429_ins_gps_utils::getINSLabelName(arinc429_ins_labels::INS_PITCH_ANGLE),
              "INS Pitch Angle");
    EXPECT_EQ(arinc429_ins_gps_utils::getINSLabelName(arinc429_ins_labels::INS_ROLL_ANGLE),
              "INS Roll Angle");
    EXPECT_EQ(arinc429_ins_gps_utils::getINSLabelName(arinc429_ins_labels::INS_BODY_PITCH_RATE),
              "INS Body Pitch Rate");
}

TEST(ARINC429LabelNameTest, GPSLabelNames) {
    EXPECT_EQ(arinc429_ins_gps_utils::getGPSLabelName(arinc429_gps_labels::GPS_HDOP),
              "GPS HDOP");
    EXPECT_EQ(arinc429_ins_gps_utils::getGPSLabelName(arinc429_gps_labels::GPS_HPL),
              "GPS Horizontal Protection Level");
    EXPECT_EQ(arinc429_ins_gps_utils::getGPSLabelName(arinc429_gps_labels::GPS_RAIM_STATUS),
              "GPS RAIM Status");
}

// Adapter Tests

TEST_F(ARINC429INSGPSLabelsTest, InitializationSuccess) {
    EXPECT_TRUE(adapter_->isInitialized());
}

TEST_F(ARINC429INSGPSLabelsTest, DoubleInitializationReturnsAlreadyInitialized) {
    StatusCode status = adapter_->initialize();
    EXPECT_EQ(status, StatusCode::ALREADY_INITIALIZED);
}

TEST_F(ARINC429INSGPSLabelsTest, ShutdownSuccess) {
    StatusCode status = adapter_->shutdown();
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_FALSE(adapter_->isInitialized());
}

TEST_F(ARINC429INSGPSLabelsTest, GetComplianceStatusInitially) {
    auto status = adapter_->getComplianceStatus();
    EXPECT_FALSE(status.all_ins_channels_receiving);
    EXPECT_FALSE(status.all_gps_channels_receiving);
    EXPECT_EQ(status.ins_words_received, 0u);
    EXPECT_EQ(status.gps_words_received, 0u);
}

TEST_F(ARINC429INSGPSLabelsTest, GenerateComplianceReportNotEmpty) {
    std::string report = adapter_->generateComplianceReport();
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("IR-SIF-02"), std::string::npos);
    EXPECT_NE(report.find("ARINC 429"), std::string::npos);
}

TEST_F(ARINC429INSGPSLabelsTest, ProcessINSWordUpdatesStatistics) {
    ARINC429Word word;
    word.setLabel(arinc429_ins_labels::INS_PITCH_ANGLE);
    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();

    adapter_->processINSWord(0, word);

    auto status = adapter_->getComplianceStatus();
    EXPECT_EQ(status.ins_words_received, 1u);
}

TEST_F(ARINC429INSGPSLabelsTest, ProcessGPSWordUpdatesStatistics) {
    ARINC429Word word;
    word.setLabel(arinc429_gps_labels::GPS_LATITUDE_COARSE);
    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();

    adapter_->processGPSWord(0, word);

    auto status = adapter_->getComplianceStatus();
    EXPECT_EQ(status.gps_words_received, 1u);
}

TEST_F(ARINC429INSGPSLabelsTest, ResetStatistics) {
    ARINC429Word word;
    word.setLabel(arinc429_ins_labels::INS_PITCH_ANGLE);
    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();
    adapter_->processINSWord(0, word);

    adapter_->resetStatistics();

    auto status = adapter_->getComplianceStatus();
    EXPECT_EQ(status.ins_words_received, 0u);
    EXPECT_EQ(status.gps_words_received, 0u);
}

TEST_F(ARINC429INSGPSLabelsTest, GetFusedNavigationDataInitiallyInvalid) {
    auto fused = adapter_->getFusedNavigationData();
    EXPECT_FALSE(fused.navigation_valid);
}

// Factory Tests

TEST(ARINC429INSGPSAdapterFactoryTest, CreateDualChannel) {
    auto adapter = ARINC429INSGPSAdapterFactory::createDualChannel();
    EXPECT_NE(adapter, nullptr);
    EXPECT_EQ(adapter->initialize(), StatusCode::OK);
    EXPECT_TRUE(adapter->isInitialized());
}

TEST(ARINC429INSGPSAdapterFactoryTest, CreateTripleChannel) {
    auto adapter = ARINC429INSGPSAdapterFactory::createTripleChannel();
    EXPECT_NE(adapter, nullptr);
    EXPECT_EQ(adapter->initialize(), StatusCode::OK);
}

TEST(ARINC429INSGPSAdapterFactoryTest, CreateWithCustomConfig) {
    ARINC429INSGPSAdapter::Config config;
    config.num_ins_channels = 3;
    config.num_gps_channels = 2;
    config.enable_ins_voting = false;
    config.min_update_rate_hz = 100.0;

    auto adapter = ARINC429INSGPSAdapterFactory::create(config);
    EXPECT_NE(adapter, nullptr);
    EXPECT_EQ(adapter->initialize(), StatusCode::OK);
}

// Cross Channel Comparison Tests

TEST(ARINC429CrossChannelTest, CompareINSChannelsIdentical) {
    ARINC429INSGPSAdapter::INSChannelData ch1, ch2;
    ch1.is_valid = true;
    ch1.latitude_deg = 45.0;
    ch1.longitude_deg = -122.0;
    ch1.pitch_deg = 5.0;
    ch1.roll_deg = 10.0;
    ch1.heading_deg = 180.0;

    ch2 = ch1;

    EXPECT_TRUE(arinc429_ins_gps_utils::compareINSChannels(ch1, ch2, 100.0, 2.0));
}

TEST(ARINC429CrossChannelTest, CompareINSChannelsSmallDifference) {
    ARINC429INSGPSAdapter::INSChannelData ch1, ch2;
    ch1.is_valid = true;
    ch1.latitude_deg = 45.0;
    ch1.longitude_deg = -122.0;
    ch1.pitch_deg = 5.0;
    ch1.roll_deg = 10.0;
    ch1.heading_deg = 180.0;

    ch2 = ch1;
    ch2.latitude_deg = 45.0001;
    ch2.pitch_deg = 5.5;

    EXPECT_TRUE(arinc429_ins_gps_utils::compareINSChannels(ch1, ch2, 100.0, 1.0));
}

TEST(ARINC429CrossChannelTest, CompareINSChannelsLargeDifference) {
    ARINC429INSGPSAdapter::INSChannelData ch1, ch2;
    ch1.is_valid = true;
    ch1.latitude_deg = 45.0;
    ch1.longitude_deg = -122.0;
    ch1.pitch_deg = 5.0;
    ch1.roll_deg = 10.0;
    ch1.heading_deg = 180.0;

    ch2 = ch1;
    ch2.latitude_deg = 45.1;

    EXPECT_FALSE(arinc429_ins_gps_utils::compareINSChannels(ch1, ch2, 100.0, 1.0));
}

TEST(ARINC429CrossChannelTest, CompareGPSChannelsIdentical) {
    ARINC429INSGPSAdapter::GPSChannelData ch1, ch2;
    ch1.is_valid = true;
    ch1.latitude_deg = 37.7749;
    ch1.longitude_deg = -122.4194;

    ch2 = ch1;

    EXPECT_TRUE(arinc429_ins_gps_utils::compareGPSChannels(ch1, ch2, 50.0));
}

TEST(ARINC429CrossChannelTest, CompareGPSChannelsInvalidChannels) {
    ARINC429INSGPSAdapter::GPSChannelData ch1, ch2;
    ch1.is_valid = false;
    ch2.is_valid = true;

    EXPECT_FALSE(arinc429_ins_gps_utils::compareGPSChannels(ch1, ch2, 50.0));
}

// IR-SIF-02 Compliance Verification Test

TEST_F(ARINC429INSGPSLabelsTest, IRSIF02ComplianceReportContainsRequiredElements) {
    std::string report = adapter_->generateComplianceReport();

    EXPECT_NE(report.find("IR-SIF-02"), std::string::npos);
    EXPECT_NE(report.find("ARINC 429"), std::string::npos);
    EXPECT_NE(report.find("INS"), std::string::npos);
    EXPECT_NE(report.find("GPS"), std::string::npos);
    EXPECT_NE(report.find("DAL"), std::string::npos);
    EXPECT_NE(report.find("Label"), std::string::npos);
}

TEST_F(ARINC429INSGPSLabelsTest, IRSIF02ComplianceReportListsLabels) {
    std::string report = adapter_->generateComplianceReport();

    EXPECT_NE(report.find("0310"), std::string::npos);
    EXPECT_NE(report.find("0324"), std::string::npos);
    EXPECT_NE(report.find("0326"), std::string::npos);
    EXPECT_NE(report.find("0110"), std::string::npos);
    EXPECT_NE(report.find("0377"), std::string::npos);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
