#include "calibration/aircraft_temperature_calibration.h"
#include "calibration/temperature_compensation.h"
#include "aircraft_configuration.h"
#include <gtest/gtest.h>
#include <cmath>

namespace ap {
namespace calibration {
namespace test {

class AircraftTemperatureCalibrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        provider_ = std::make_unique<AircraftTemperatureCalibrationProvider>();
    }

    void TearDown() override {
        provider_.reset();
    }

    std::unique_ptr<AircraftTemperatureCalibrationProvider> provider_;
};

TEST_F(AircraftTemperatureCalibrationTest, InitializeNarrowBody) {
    auto status = provider_->initialize(AircraftType::GENERIC_NARROW_BODY);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(provider_->isCalibrationValid());
}

TEST_F(AircraftTemperatureCalibrationTest, InitializeWideBody) {
    auto status = provider_->initialize(AircraftType::GENERIC_WIDE_BODY);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(provider_->isCalibrationValid());
}

TEST_F(AircraftTemperatureCalibrationTest, InitializeRegionalJet) {
    auto status = provider_->initialize(AircraftType::GENERIC_REGIONAL);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(provider_->isCalibrationValid());
}

TEST_F(AircraftTemperatureCalibrationTest, InitializeBusinessJet) {
    auto status = provider_->initialize(AircraftType::GENERIC_BUSINESS);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(provider_->isCalibrationValid());
}

TEST_F(AircraftTemperatureCalibrationTest, InitializeCommuter) {
    auto status = provider_->initialize(AircraftType::GENERIC_COMMUTER);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(provider_->isCalibrationValid());
}

TEST_F(AircraftTemperatureCalibrationTest, PitotStaticCoefficientsHaveLookupTable) {
    provider_->initialize(AircraftType::GENERIC_NARROW_BODY);

    auto coef = provider_->getPitotStaticCoefficients("pitot_primary", 0);
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_GE(coef.lookup_table.size(), 10);
    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_TRUE(coef.coefficients_valid);
}

TEST_F(AircraftTemperatureCalibrationTest, AoACoefficientsHaveLookupTable) {
    provider_->initialize(AircraftType::GENERIC_NARROW_BODY);

    auto coef = provider_->getAoACoefficients("aoa_primary", 0);
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_GE(coef.lookup_table.size(), 10);
    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_TRUE(coef.coefficients_valid);
}

TEST_F(AircraftTemperatureCalibrationTest, GyroCoefficientsHaveLookupTable) {
    provider_->initialize(AircraftType::GENERIC_NARROW_BODY);

    auto coef = provider_->getGyroCoefficients("gyro_x", 'X');
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_GE(coef.lookup_table.size(), 10);
    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_TRUE(coef.coefficients_valid);
}

TEST_F(AircraftTemperatureCalibrationTest, AccelerometerCoefficientsHaveLookupTable) {
    provider_->initialize(AircraftType::GENERIC_NARROW_BODY);

    auto coef = provider_->getAccelerometerCoefficients("accel_x", 'X');
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_GE(coef.lookup_table.size(), 10);
    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_TRUE(coef.coefficients_valid);
}

TEST_F(AircraftTemperatureCalibrationTest, LookupTableMonotonicallyIncreasingTemperature) {
    provider_->initialize(AircraftType::GENERIC_NARROW_BODY);

    auto coef = provider_->getPitotStaticCoefficients("pitot_primary", 0);

    for (size_t i = 1; i < coef.lookup_table.size(); ++i) {
        EXPECT_GT(coef.lookup_table[i].temperature_c,
                  coef.lookup_table[i - 1].temperature_c);
    }
}

TEST_F(AircraftTemperatureCalibrationTest, CorrectionFactorsWithinReasonableBounds) {
    provider_->initialize(AircraftType::GENERIC_NARROW_BODY);

    auto coef = provider_->getPitotStaticCoefficients("pitot_primary", 0);

    for (const auto& point : coef.lookup_table) {
        EXPECT_GE(point.correction_factor, 0.9);
        EXPECT_LE(point.correction_factor, 1.1);
    }
}

TEST_F(AircraftTemperatureCalibrationTest, ReferenceTemperatureCorrectionIsUnity) {
    provider_->initialize(AircraftType::GENERIC_NARROW_BODY);

    auto coef = provider_->getPitotStaticCoefficients("pitot_primary", 0);

    double ref_temp = coef.reference_temp_c;
    double correction_at_ref = 0.0;

    for (size_t i = 0; i < coef.lookup_table.size() - 1; ++i) {
        if (coef.lookup_table[i].temperature_c <= ref_temp &&
            coef.lookup_table[i + 1].temperature_c >= ref_temp) {

            double t1 = coef.lookup_table[i].temperature_c;
            double t2 = coef.lookup_table[i + 1].temperature_c;
            double f1 = coef.lookup_table[i].correction_factor;
            double f2 = coef.lookup_table[i + 1].correction_factor;

            double fraction = (ref_temp - t1) / (t2 - t1);
            correction_at_ref = f1 + fraction * (f2 - f1);
            break;
        }
    }

    EXPECT_NEAR(correction_at_ref, 1.0, 0.01);
}

TEST_F(AircraftTemperatureCalibrationTest, CalibrationDataSetHasAllSensorTypes) {
    provider_->initialize(AircraftType::GENERIC_NARROW_BODY);

    const auto& data_set = provider_->getCalibrationDataSet();

    EXPECT_FALSE(data_set.pitot_static_profiles.empty());
    EXPECT_FALSE(data_set.aoa_profiles.empty());
    EXPECT_FALSE(data_set.gyro_profiles.empty());
    EXPECT_FALSE(data_set.accelerometer_profiles.empty());
}

TEST_F(AircraftTemperatureCalibrationTest, ValidateCalibrationIntegrity) {
    provider_->initialize(AircraftType::GENERIC_NARROW_BODY);

    auto status = provider_->validateCalibrationIntegrity();
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

TEST_F(AircraftTemperatureCalibrationTest, CalibrationDaysRemainingPositive) {
    provider_->initialize(AircraftType::GENERIC_NARROW_BODY);

    int days_remaining = provider_->getCalibrationDaysRemaining();
    EXPECT_GT(days_remaining, 0);
}

TEST_F(AircraftTemperatureCalibrationTest, DifferentAircraftTypesHaveDifferentCalibration) {
    AircraftTemperatureCalibrationProvider provider_narrow;
    AircraftTemperatureCalibrationProvider provider_wide;

    provider_narrow.initialize(AircraftType::GENERIC_NARROW_BODY);
    provider_wide.initialize(AircraftType::GENERIC_WIDE_BODY);

    auto coef_narrow = provider_narrow.getPitotStaticCoefficients("pitot", 0);
    auto coef_wide = provider_wide.getPitotStaticCoefficients("pitot", 0);

    EXPECT_NE(coef_narrow.lookup_table[0].correction_factor,
              coef_wide.lookup_table[0].correction_factor);
}

class AircraftTemperatureCompensationFactoryTest : public ::testing::Test {
protected:
    TemperatureCompensator compensator_;

    void SetUp() override {
        TemperatureCompensationConfig config;
        config.max_correction_magnitude = 0.1;
        config.enable_extrapolation = false;
        config.fail_safe_on_temp_invalid = true;
        config.min_update_interval_ms = 0.0;
        config.temperature_filter_tau_s = 0.0;
        compensator_.initialize(config);
    }
};

TEST_F(AircraftTemperatureCompensationFactoryTest, CreatePitotStaticForNarrowBody) {
    auto coef = AircraftTemperatureCompensationFactory::createPitotStaticCoefficients(
        "pitot_test", AircraftType::GENERIC_NARROW_BODY, SensorInstallationPosition::NOSE_MOUNTED);

    EXPECT_EQ(coef.sensor_type, TemperatureSensitiveSensorType::PITOT_STATIC);
    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_TRUE(coef.coefficients_valid);
}

TEST_F(AircraftTemperatureCompensationFactoryTest, CreateAoAForBusinessJet) {
    auto coef = AircraftTemperatureCompensationFactory::createAoACoefficients(
        "aoa_test", AircraftType::GENERIC_BUSINESS);

    EXPECT_EQ(coef.sensor_type, TemperatureSensitiveSensorType::ANGLE_OF_ATTACK);
    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_TRUE(coef.coefficients_valid);
}

TEST_F(AircraftTemperatureCompensationFactoryTest, CreateGyroForRegionalJet) {
    auto coef = AircraftTemperatureCompensationFactory::createGyroCoefficients(
        "gyro_test", AircraftType::GENERIC_REGIONAL, 'Y');

    EXPECT_EQ(coef.sensor_type, TemperatureSensitiveSensorType::INERTIAL_GYRO);
    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_TRUE(coef.coefficients_valid);
}

TEST_F(AircraftTemperatureCompensationFactoryTest, CreateAccelerometerForCommuter) {
    auto coef = AircraftTemperatureCompensationFactory::createAccelerometerCoefficients(
        "accel_test", AircraftType::GENERIC_COMMUTER, 'Z');

    EXPECT_EQ(coef.sensor_type, TemperatureSensitiveSensorType::INERTIAL_ACCELEROMETER);
    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_TRUE(coef.coefficients_valid);
}

TEST_F(AircraftTemperatureCompensationFactoryTest, CreateCompleteSensorSet) {
    AircraftConfiguration config(AircraftType::GENERIC_NARROW_BODY);

    auto sensor_set = AircraftTemperatureCompensationFactory::createCompleteSensorSet(config);

    EXPECT_TRUE(sensor_set.find("pitot_primary") != sensor_set.end());
    EXPECT_TRUE(sensor_set.find("pitot_secondary") != sensor_set.end());
    EXPECT_TRUE(sensor_set.find("aoa_primary") != sensor_set.end());
    EXPECT_TRUE(sensor_set.find("aoa_secondary") != sensor_set.end());
    EXPECT_TRUE(sensor_set.find("gyro_x") != sensor_set.end());
    EXPECT_TRUE(sensor_set.find("gyro_y") != sensor_set.end());
    EXPECT_TRUE(sensor_set.find("gyro_z") != sensor_set.end());
    EXPECT_TRUE(sensor_set.find("accel_x") != sensor_set.end());
    EXPECT_TRUE(sensor_set.find("accel_y") != sensor_set.end());
    EXPECT_TRUE(sensor_set.find("accel_z") != sensor_set.end());
}

TEST_F(AircraftTemperatureCompensationFactoryTest, PiecewiseCompensationAtColdTemperature) {
    auto coef = AircraftTemperatureCompensationFactory::createPitotStaticCoefficients(
        "pitot_cold_test", AircraftType::GENERIC_NARROW_BODY,
        SensorInstallationPosition::NOSE_MOUNTED);

    compensator_.registerSensor(coef);

    double raw_airspeed = 250.0;
    double cold_temp = -40.0;

    auto reading = compensator_.applyTemperatureCompensation(
        "pitot_cold_test", raw_airspeed, cold_temp);

    EXPECT_TRUE(reading.correction_applied_flag);
    EXPECT_GT(reading.corrected_value, raw_airspeed);
}

TEST_F(AircraftTemperatureCompensationFactoryTest, PiecewiseCompensationAtHotTemperature) {
    auto coef = AircraftTemperatureCompensationFactory::createPitotStaticCoefficients(
        "pitot_hot_test", AircraftType::GENERIC_NARROW_BODY,
        SensorInstallationPosition::NOSE_MOUNTED);

    compensator_.registerSensor(coef);

    double raw_airspeed = 250.0;
    double hot_temp = 60.0;

    auto reading = compensator_.applyTemperatureCompensation(
        "pitot_hot_test", raw_airspeed, hot_temp);

    EXPECT_TRUE(reading.correction_applied_flag);
    EXPECT_LT(reading.corrected_value, raw_airspeed);
}

TEST_F(AircraftTemperatureCompensationFactoryTest, PiecewiseCompensationAtReferenceTemperature) {
    auto coef = AircraftTemperatureCompensationFactory::createPitotStaticCoefficients(
        "pitot_ref_test", AircraftType::GENERIC_NARROW_BODY,
        SensorInstallationPosition::NOSE_MOUNTED);

    compensator_.registerSensor(coef);

    double raw_airspeed = 250.0;
    double ref_temp = coef.reference_temp_c;

    auto reading = compensator_.applyTemperatureCompensation(
        "pitot_ref_test", raw_airspeed, ref_temp);

    EXPECT_TRUE(reading.correction_applied_flag);
    EXPECT_NEAR(reading.corrected_value, raw_airspeed, raw_airspeed * 0.01);
}

TEST_F(AircraftTemperatureCompensationFactoryTest, InterpolationBetweenLookupPoints) {
    auto coef = AircraftTemperatureCompensationFactory::createPitotStaticCoefficients(
        "pitot_interp_test", AircraftType::GENERIC_NARROW_BODY,
        SensorInstallationPosition::NOSE_MOUNTED);

    compensator_.registerSensor(coef);

    double raw_value = 100.0;
    double temp_low = -35.0;
    double temp_mid = -30.0;
    double temp_high = -25.0;

    auto reading_low = compensator_.applyTemperatureCompensation(
        "pitot_interp_test", raw_value, temp_low);
    auto reading_mid = compensator_.applyTemperatureCompensation(
        "pitot_interp_test", raw_value, temp_mid);
    auto reading_high = compensator_.applyTemperatureCompensation(
        "pitot_interp_test", raw_value, temp_high);

    EXPECT_GT(reading_low.corrected_value, reading_mid.corrected_value);
    EXPECT_GT(reading_mid.corrected_value, reading_high.corrected_value);
}

TEST_F(AircraftTemperatureCompensationFactoryTest, PositionAffectsCalibration) {
    auto coef_nose = AircraftTemperatureCompensationFactory::createPitotStaticCoefficients(
        "pitot_nose", AircraftType::GENERIC_NARROW_BODY,
        SensorInstallationPosition::NOSE_MOUNTED);

    auto coef_fuselage = AircraftTemperatureCompensationFactory::createPitotStaticCoefficients(
        "pitot_fuselage", AircraftType::GENERIC_NARROW_BODY,
        SensorInstallationPosition::FUSELAGE_SIDE);

    auto coef_engine = AircraftTemperatureCompensationFactory::createPitotStaticCoefficients(
        "pitot_engine", AircraftType::GENERIC_NARROW_BODY,
        SensorInstallationPosition::ENGINE_NACELLE);

    double cold_correction_nose = coef_nose.lookup_table.front().correction_factor;
    double cold_correction_fuselage = coef_fuselage.lookup_table.front().correction_factor;
    double cold_correction_engine = coef_engine.lookup_table.front().correction_factor;

    EXPECT_LT(cold_correction_nose, cold_correction_fuselage);
    EXPECT_LT(cold_correction_fuselage, cold_correction_engine);
}

class OriginalFactoryLookupTableTest : public ::testing::Test {
protected:
    void SetUp() override {
    }
};

TEST_F(OriginalFactoryLookupTableTest, CreatePitotStaticHasLookupTable) {
    auto coef = TemperatureCompensationFactory::createPitotStaticCoefficients("pitot_test");

    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_GE(coef.lookup_table.size(), 10);
}

TEST_F(OriginalFactoryLookupTableTest, CreateAoAHasLookupTable) {
    auto coef = TemperatureCompensationFactory::createAoACoefficients("aoa_test");

    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_GE(coef.lookup_table.size(), 10);
}

TEST_F(OriginalFactoryLookupTableTest, CreateGyroHasLookupTable) {
    auto coef = TemperatureCompensationFactory::createGyroCoefficients("gyro_test");

    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_GE(coef.lookup_table.size(), 10);
}

TEST_F(OriginalFactoryLookupTableTest, CreateAccelerometerHasLookupTable) {
    auto coef = TemperatureCompensationFactory::createAccelerometerCoefficients("accel_test");

    EXPECT_EQ(coef.model_type, CompensationModelType::PIECEWISE_LINEAR);
    EXPECT_FALSE(coef.lookup_table.empty());
    EXPECT_GE(coef.lookup_table.size(), 10);
}

TEST_F(OriginalFactoryLookupTableTest, PitotStaticLookupTableSortedByTemperature) {
    auto coef = TemperatureCompensationFactory::createPitotStaticCoefficients("pitot_sorted_test");

    for (size_t i = 1; i < coef.lookup_table.size(); ++i) {
        EXPECT_GT(coef.lookup_table[i].temperature_c,
                  coef.lookup_table[i - 1].temperature_c);
    }
}

TEST_F(OriginalFactoryLookupTableTest, CorrectionsWithinValidRange) {
    auto coef = TemperatureCompensationFactory::createPitotStaticCoefficients("pitot_range_test");

    for (const auto& point : coef.lookup_table) {
        EXPECT_GE(point.correction_factor, 0.95);
        EXPECT_LE(point.correction_factor, 1.05);
    }
}

class TemperatureCompensationIntegrationTest : public ::testing::Test {
protected:
    std::unique_ptr<TemperatureCompensator> compensator_;

    void SetUp() override {
        compensator_ = TemperatureCompensationFactory::createDALACompensator();
    }
};

TEST_F(TemperatureCompensationIntegrationTest, RegisterAndApplyAircraftSpecificCalibration) {
    auto coef = AircraftTemperatureCompensationFactory::createPitotStaticCoefficients(
        "pitot_integration", AircraftType::GENERIC_WIDE_BODY,
        SensorInstallationPosition::NOSE_MOUNTED);

    auto status = compensator_->registerSensor(coef);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    double test_values[] = {100.0, 250.0, 400.0};
    double test_temps[] = {-40.0, 0.0, 25.0, 50.0, 80.0};

    for (double value : test_values) {
        for (double temp : test_temps) {
            auto reading = compensator_->applyTemperatureCompensation(
                "pitot_integration", value, temp);

            EXPECT_TRUE(reading.correction_applied_flag);
            EXPECT_TRUE(reading.correction_valid);
            EXPECT_GT(reading.correction_confidence, 0.5);
        }
    }
}

TEST_F(TemperatureCompensationIntegrationTest, MultiSensorCalibrationSet) {
    AircraftConfiguration config(AircraftType::GENERIC_BUSINESS);

    auto sensor_set = AircraftTemperatureCompensationFactory::createCompleteSensorSet(config);

    for (const auto& [sensor_id, coef] : sensor_set) {
        auto status = compensator_->registerSensor(coef);
        EXPECT_EQ(status, StatusCode::SUCCESS);
    }

    auto sensors = compensator_->getRegisteredSensors();
    EXPECT_EQ(sensors.size(), sensor_set.size());

    for (const auto& sensor_id : sensors) {
        auto coef_opt = compensator_->getCoefficients(sensor_id);
        EXPECT_TRUE(coef_opt.has_value());
        EXPECT_FALSE(coef_opt->lookup_table.empty());
    }
}

TEST_F(TemperatureCompensationIntegrationTest, CompareAircraftTypeCalibrations) {
    auto coef_narrow = AircraftTemperatureCompensationFactory::createAoACoefficients(
        "aoa_narrow", AircraftType::GENERIC_NARROW_BODY);
    auto coef_commuter = AircraftTemperatureCompensationFactory::createAoACoefficients(
        "aoa_commuter", AircraftType::GENERIC_COMMUTER);

    compensator_->registerSensor(coef_narrow);
    compensator_->registerSensor(coef_commuter);

    double raw_aoa = 8.0;
    double cold_temp = -30.0;

    auto reading_narrow = compensator_->applyTemperatureCompensation(
        "aoa_narrow", raw_aoa, cold_temp);
    auto reading_commuter = compensator_->applyTemperatureCompensation(
        "aoa_commuter", raw_aoa, cold_temp);

    EXPECT_NE(reading_narrow.corrected_value, reading_commuter.corrected_value);
}

} // namespace test
} // namespace calibration
} // namespace ap
