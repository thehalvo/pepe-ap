/**
 * @file test_unified_temperature_envelope_validator.cpp
 * @brief Unit tests for Unified Temperature Envelope Validator per SR-SIF-02
 *
 * Requirements Traceability:
 *   SR-SIF-02: DAL A for advanced corrections affecting safety
 *   FR-SIF-04: Independent sources for critical sensor types
 *   DR-SIF-01: Input validation including range checks
 *   SR-SIF-04: Power up self tests for malfunctioning detection
 *   SR-SIF-05: Periodic BIT including reasonableness checks
 */

#include "unified_temperature_envelope_validator.h"
#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include <cmath>

namespace ap {
namespace test {

class UnifiedTemperatureEnvelopeValidatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        UnifiedTemperatureValidatorConfig config;
        config.validation_rate_hz = 100.0;
        config.fault_persistence_seconds = 0.1;
        config.hysteresis_celsius = 1.0;
        config.rate_calculation_window_seconds = 0.1;
        config.rate_samples_required = 5;
        validator_ = std::make_unique<UnifiedTemperatureEnvelopeValidator>(config);
        ASSERT_EQ(validator_->initialize(), StatusCode::SUCCESS);
    }

    void TearDown() override {
        validator_.reset();
    }

    std::unique_ptr<UnifiedTemperatureEnvelopeValidator> validator_;
};

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, InitializationSuccess) {
    EXPECT_FALSE(validator_->hasActiveFault());
    EXPECT_EQ(validator_->getActiveFaultCount(), 0u);
    EXPECT_TRUE(validator_->getRegisteredSensors().empty());
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, RegisterAndUnregisterSensor) {
    EXPECT_EQ(validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC),
              StatusCode::SUCCESS);

    auto sensors = validator_->getRegisteredSensors();
    ASSERT_EQ(sensors.size(), 1u);
    EXPECT_EQ(sensors[0], "PITOT_1");

    EXPECT_EQ(validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC),
              StatusCode::ALREADY_EXISTS);

    EXPECT_EQ(validator_->unregisterSensor("PITOT_1"), StatusCode::SUCCESS);
    EXPECT_TRUE(validator_->getRegisteredSensors().empty());

    EXPECT_EQ(validator_->unregisterSensor("NONEXISTENT"), StatusCode::NOT_FOUND);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, ValidateTemperatureWithinEnvelope) {
    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);

    auto result = validator_->validateSensorTemperature("PITOT_1", 20.0);

    EXPECT_TRUE(result.is_within_envelope);
    EXPECT_EQ(result.severity, TemperatureFaultSeverity::NORMAL);
    EXPECT_EQ(result.fault_type, TemperatureFaultType::NONE);
    EXPECT_GT(result.margin_to_min_celsius, 0);
    EXPECT_GT(result.margin_to_max_celsius, 0);
    EXPECT_FALSE(result.derating_active);
    EXPECT_DOUBLE_EQ(result.derating_factor, 1.0);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, ValidateTemperatureOvertemperatureFault) {
    validator_->registerSensor("GPS_1", TemperatureQualifiedSensorType::GPS_RECEIVER);

    auto result = validator_->validateSensorTemperature("GPS_1", 60.0);

    EXPECT_FALSE(result.is_within_envelope);
    EXPECT_EQ(result.fault_type, TemperatureFaultType::OVERTEMPERATURE_OPERATIONAL);
    EXPECT_TRUE(result.severity == TemperatureFaultSeverity::FAULT ||
                result.severity == TemperatureFaultSeverity::CRITICAL);
    EXPECT_LT(result.margin_to_max_celsius, 0);
    EXPECT_FALSE(result.fault_message.empty());
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, ValidateTemperatureUndertemperatureFault) {
    validator_->registerSensor("DISPLAY_1", TemperatureQualifiedSensorType::DISPLAY_UNIT);

    auto result = validator_->validateSensorTemperature("DISPLAY_1", -30.0);

    EXPECT_FALSE(result.is_within_envelope);
    EXPECT_EQ(result.fault_type, TemperatureFaultType::UNDERTEMPERATURE_OPERATIONAL);
    EXPECT_TRUE(result.severity == TemperatureFaultSeverity::FAULT ||
                result.severity == TemperatureFaultSeverity::CRITICAL);
    EXPECT_LT(result.margin_to_min_celsius, 0);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, ValidateTemperatureCautionZone) {
    validator_->registerSensor("FCC_1", TemperatureQualifiedSensorType::FLIGHT_CONTROL_COMPUTER);

    auto limits = validator_->getQualifiedLimits(TemperatureQualifiedSensorType::FLIGHT_CONTROL_COMPUTER);
    double near_max = limits.operational_max_celsius - 5.0;

    auto result = validator_->validateSensorTemperature("FCC_1", near_max);

    EXPECT_TRUE(result.is_within_envelope);
    EXPECT_TRUE(result.severity == TemperatureFaultSeverity::CAUTION ||
                result.severity == TemperatureFaultSeverity::WARNING ||
                result.severity == TemperatureFaultSeverity::NORMAL);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, ValidateDerating) {
    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);

    auto limits = validator_->getQualifiedLimits(TemperatureQualifiedSensorType::PITOT_STATIC);
    double derating_temp = limits.derating_start_celsius + 5.0;

    auto result = validator_->validateSensorTemperature("PITOT_1", derating_temp);

    EXPECT_TRUE(result.derating_active);
    EXPECT_LT(result.derating_factor, 1.0);
    EXPECT_GT(result.derating_factor, 0.0);

    double expected_derating = 1.0 - (5.0 * limits.derating_factor_per_degree);
    EXPECT_NEAR(result.derating_factor, expected_derating, 0.01);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, ValidateDeratingCalculation) {
    validator_->registerSensor("INS_1", TemperatureQualifiedSensorType::INERTIAL_NAVIGATION);

    auto limits = validator_->getQualifiedLimits(TemperatureQualifiedSensorType::INERTIAL_NAVIGATION);

    double factor_below = validator_->calculateDeratingFactor("INS_1", limits.derating_start_celsius - 10.0);
    EXPECT_DOUBLE_EQ(factor_below, 1.0);

    double factor_at = validator_->calculateDeratingFactor("INS_1", limits.derating_start_celsius);
    EXPECT_DOUBLE_EQ(factor_at, 1.0);

    double factor_above = validator_->calculateDeratingFactor("INS_1", limits.derating_start_celsius + 10.0);
    EXPECT_LT(factor_above, 1.0);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, ValidateAllSensors) {
    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);
    validator_->registerSensor("GPS_1", TemperatureQualifiedSensorType::GPS_RECEIVER);
    validator_->registerSensor("INS_1", TemperatureQualifiedSensorType::INERTIAL_NAVIGATION);

    std::map<std::string, double> readings = {
        {"PITOT_1", 25.0},
        {"GPS_1", 30.0},
        {"INS_1", 35.0}
    };

    auto results = validator_->validateAllSensors(readings);

    ASSERT_EQ(results.size(), 3u);
    for (const auto& result : results) {
        EXPECT_TRUE(result.is_within_envelope);
        EXPECT_EQ(result.fault_type, TemperatureFaultType::NONE);
    }
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, ValidateStartupEnvelope) {
    validator_->registerSensor("GPS_1", TemperatureQualifiedSensorType::GPS_RECEIVER);

    auto limits = validator_->getQualifiedLimits(TemperatureQualifiedSensorType::GPS_RECEIVER);

    auto result_operational = validator_->validateSensorTemperature(
        "GPS_1", limits.startup_max_celsius - 5.0, TemperatureEnvelopeCategory::OPERATIONAL);
    EXPECT_FALSE(result_operational.is_within_envelope);

    auto result_startup = validator_->validateSensorTemperature(
        "GPS_1", limits.startup_max_celsius - 5.0, TemperatureEnvelopeCategory::STARTUP);
    EXPECT_TRUE(result_startup.is_within_envelope);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, FaultCallbackInvocation) {
    bool callback_invoked = false;
    TemperatureFaultEvent received_fault;

    validator_->setFaultCallback([&](const TemperatureFaultEvent& fault) {
        callback_invoked = true;
        received_fault = fault;
    });

    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);

    validator_->validateSensorTemperature("PITOT_1", 100.0);

    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    validator_->validateSensorTemperature("PITOT_1", 100.0);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(received_fault.sensor_id, "PITOT_1");
    EXPECT_EQ(received_fault.fault_type, TemperatureFaultType::OVERTEMPERATURE_OPERATIONAL);
    EXPECT_TRUE(received_fault.is_active);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, FaultClearedCallback) {
    bool fault_callback_invoked = false;
    bool cleared_callback_invoked = false;

    validator_->setFaultCallback([&](const TemperatureFaultEvent& fault) {
        fault_callback_invoked = true;
    });

    validator_->setFaultClearedCallback([&](const TemperatureFaultEvent& fault) {
        cleared_callback_invoked = true;
    });

    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);

    validator_->validateSensorTemperature("PITOT_1", 100.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    validator_->validateSensorTemperature("PITOT_1", 100.0);

    EXPECT_TRUE(validator_->hasActiveFault());

    validator_->validateSensorTemperature("PITOT_1", 25.0);
    validator_->validateSensorTemperature("PITOT_1", 25.0);

    EXPECT_TRUE(fault_callback_invoked);
    EXPECT_TRUE(cleared_callback_invoked);
    EXPECT_FALSE(validator_->hasActiveFault());
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, GetActiveFaults) {
    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);
    validator_->registerSensor("GPS_1", TemperatureQualifiedSensorType::GPS_RECEIVER);

    validator_->validateSensorTemperature("PITOT_1", 100.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    validator_->validateSensorTemperature("PITOT_1", 100.0);

    auto faults = validator_->getActiveFaults();
    ASSERT_EQ(faults.size(), 1u);
    EXPECT_EQ(faults[0].sensor_id, "PITOT_1");

    auto pitot_faults = validator_->getActiveFaults("PITOT_1");
    EXPECT_EQ(pitot_faults.size(), 1u);

    auto gps_faults = validator_->getActiveFaults("GPS_1");
    EXPECT_TRUE(gps_faults.empty());
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, GetFaultHistory) {
    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);

    validator_->validateSensorTemperature("PITOT_1", 100.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    validator_->validateSensorTemperature("PITOT_1", 100.0);

    validator_->validateSensorTemperature("PITOT_1", 25.0);
    validator_->validateSensorTemperature("PITOT_1", 25.0);

    auto history = validator_->getFaultHistory();
    ASSERT_GE(history.size(), 1u);
    EXPECT_EQ(history[0].sensor_id, "PITOT_1");
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, StatisticsTracking) {
    validator_->registerSensor("INS_1", TemperatureQualifiedSensorType::INERTIAL_NAVIGATION);

    for (int i = 0; i < 100; i++) {
        validator_->validateSensorTemperature("INS_1", 25.0 + (i % 10));
    }

    auto stats = validator_->getStatistics("INS_1");
    ASSERT_TRUE(stats.has_value());

    EXPECT_EQ(stats->total_validations, 100u);
    EXPECT_GT(stats->validations_within_envelope, 0u);
    EXPECT_GT(stats->compliance_percentage, 0.0);
    EXPECT_GE(stats->mean_temperature_celsius, 25.0);
    EXPECT_LE(stats->mean_temperature_celsius, 35.0);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, ComplianceReportGeneration) {
    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);
    validator_->registerSensor("GPS_1", TemperatureQualifiedSensorType::GPS_RECEIVER);

    for (int i = 0; i < 50; i++) {
        validator_->validateSensorTemperature("PITOT_1", 25.0);
        validator_->validateSensorTemperature("GPS_1", 30.0);
    }

    auto report = validator_->generateComplianceReport();

    EXPECT_EQ(report.total_sensors_monitored, 2u);
    EXPECT_EQ(report.sensors_in_compliance, 2u);
    EXPECT_TRUE(report.all_sensors_within_envelope);
    EXPECT_GT(report.overall_compliance_percentage, 0.0);
    EXPECT_FALSE(report.report_id.empty());

    EXPECT_TRUE(report.requirement_compliance.count("SR-SIF-02") > 0);
    EXPECT_TRUE(report.requirement_compliance.count("DR-SIF-01") > 0);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, PowerOnSelfTest) {
    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);

    validator_->validateSensorTemperature("PITOT_1", 25.0,
        TemperatureEnvelopeCategory::STARTUP);

    auto result = validator_->performPowerOnSelfTest();
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, ContinuousBIT) {
    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);

    for (int i = 0; i < 20; i++) {
        validator_->validateSensorTemperature("PITOT_1", 25.0);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    auto result = validator_->performContinuousBIT();
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, ResetStatistics) {
    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);

    for (int i = 0; i < 50; i++) {
        validator_->validateSensorTemperature("PITOT_1", 25.0);
    }

    auto stats_before = validator_->getStatistics("PITOT_1");
    EXPECT_EQ(stats_before->total_validations, 50u);

    validator_->resetStatistics("PITOT_1");

    auto stats_after = validator_->getStatistics("PITOT_1");
    EXPECT_EQ(stats_after->total_validations, 0u);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, IcingConditionDetection) {
    EXPECT_TRUE(validator_->checkIcingConditions(-5.0, -3.0, true));

    EXPECT_TRUE(validator_->checkIcingConditions(0.0, -2.0, false));

    EXPECT_FALSE(validator_->checkIcingConditions(20.0, 22.0, false));

    EXPECT_FALSE(validator_->checkIcingConditions(-30.0, -28.0, false));
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, QualifiedLimitsRetrieval) {
    auto pitot_limits = validator_->getQualifiedLimits(TemperatureQualifiedSensorType::PITOT_STATIC);
    EXPECT_EQ(pitot_limits.operational_min_celsius, -55.0);
    EXPECT_EQ(pitot_limits.operational_max_celsius, 50.0);
    EXPECT_EQ(pitot_limits.sensor_dal, DAL::B);

    auto aoa_limits = validator_->getQualifiedLimits(TemperatureQualifiedSensorType::ANGLE_OF_ATTACK);
    EXPECT_EQ(aoa_limits.sensor_dal, DAL::A);

    auto fcc_limits = validator_->getQualifiedLimits(TemperatureQualifiedSensorType::FLIGHT_CONTROL_COMPUTER);
    EXPECT_EQ(fcc_limits.operational_min_celsius, -40.0);
    EXPECT_EQ(fcc_limits.operational_max_celsius, 55.0);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, UnregisteredSensorValidation) {
    auto result = validator_->validateSensorTemperature("NONEXISTENT", 25.0);

    EXPECT_FALSE(result.is_within_envelope);
    EXPECT_EQ(result.fault_type, TemperatureFaultType::TEMPERATURE_SENSOR_FAILURE);
}

TEST_F(UnifiedTemperatureEnvelopeValidatorTest, TemperatureRateCalculation) {
    validator_->registerSensor("PITOT_1", TemperatureQualifiedSensorType::PITOT_STATIC);

    for (int i = 0; i < 20; i++) {
        validator_->validateSensorTemperature("PITOT_1", 25.0);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    auto result = validator_->validateSensorTemperature("PITOT_1", 25.0);
    EXPECT_NEAR(result.temperature_rate_celsius_per_min, 0.0, 1.0);
}

class TemperatureValidatorFactoryTest : public ::testing::Test {
protected:
    void SetUp() override {}
    void TearDown() override {}
};

TEST_F(TemperatureValidatorFactoryTest, CreateDALAValidator) {
    auto validator = TemperatureValidatorFactory::createDALAValidator();
    ASSERT_NE(validator, nullptr);

    EXPECT_EQ(validator->initialize(), StatusCode::SUCCESS);

    auto config = validator->getConfig();
    EXPECT_DOUBLE_EQ(config.validation_rate_hz, 40.0);
    EXPECT_DOUBLE_EQ(config.min_compliance_percentage, 99.9);
}

TEST_F(TemperatureValidatorFactoryTest, CreateDALBValidator) {
    auto validator = TemperatureValidatorFactory::createDALBValidator();
    ASSERT_NE(validator, nullptr);

    EXPECT_EQ(validator->initialize(), StatusCode::SUCCESS);

    auto config = validator->getConfig();
    EXPECT_DOUBLE_EQ(config.validation_rate_hz, 20.0);
    EXPECT_DOUBLE_EQ(config.min_compliance_percentage, 99.0);
}

TEST_F(TemperatureValidatorFactoryTest, CreateFlightTestValidator) {
    auto validator = TemperatureValidatorFactory::createFlightTestValidator();
    ASSERT_NE(validator, nullptr);

    EXPECT_EQ(validator->initialize(), StatusCode::SUCCESS);

    auto config = validator->getConfig();
    EXPECT_DOUBLE_EQ(config.validation_rate_hz, 50.0);
    EXPECT_TRUE(config.generate_continuous_reports);
}

TEST_F(TemperatureValidatorFactoryTest, CreateHILTestValidator) {
    auto validator = TemperatureValidatorFactory::createHILTestValidator();
    ASSERT_NE(validator, nullptr);

    EXPECT_EQ(validator->initialize(), StatusCode::SUCCESS);

    auto config = validator->getConfig();
    EXPECT_DOUBLE_EQ(config.validation_rate_hz, 100.0);
    EXPECT_FALSE(config.enable_cross_sensor_validation);
}

TEST_F(TemperatureValidatorFactoryTest, CreateQualifiedLimits) {
    auto pitot_limits = TemperatureValidatorFactory::createQualifiedLimits(
        TemperatureQualifiedSensorType::PITOT_STATIC);

    EXPECT_EQ(pitot_limits.sensor_type, TemperatureQualifiedSensorType::PITOT_STATIC);
    EXPECT_EQ(pitot_limits.operational_min_celsius, -55.0);
    EXPECT_EQ(pitot_limits.operational_max_celsius, 50.0);
}

} // namespace test
} // namespace ap
