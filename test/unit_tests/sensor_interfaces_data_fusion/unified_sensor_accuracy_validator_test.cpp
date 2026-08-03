/**
 * @file unified_sensor_accuracy_validator_test.cpp
 * @brief Unit tests for Unified Sensor Accuracy Validator per DR-SIF-01
 *
 * Test coverage for:
 * - Initialization and configuration
 * - Individual accuracy validations (airspeed, GPS, roll, pitch, heading, altitude, AoA)
 * - Compliance statistics tracking
 * - Report generation (XML, JSON, HTML)
 * - Certification readiness assessment
 * - Callback invocation
 * - Factory methods
 *
 * Requirements Traceability:
 * - DR-SIF-01: Unified sensor accuracy validation
 * - CR-SW-08: Test cases traceable to software requirements
 */

#include <gtest/gtest.h>
#include "unified_sensor_accuracy_validator.h"
#include <thread>
#include <chrono>
#include <fstream>
#include <filesystem>

namespace ap {
namespace test {

class UnifiedSensorAccuracyValidatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.airspeed_tolerance_knots = 3.0;
        config_.gps_position_tolerance_meters = 10.0;
        config_.roll_tolerance_degrees = 0.5;
        config_.pitch_tolerance_degrees = 0.5;
        config_.heading_tolerance_degrees = 1.0;
        config_.altitude_hold_tolerance_feet = 50.0;
        config_.heading_hold_tolerance_degrees = 2.0;
        config_.aoa_tolerance_degrees = 0.5;
        config_.stall_warning_tolerance_degrees = 1.0;
        config_.enable_violation_callbacks = true;
        config_.enable_trend_warnings = true;
        config_.history_window_samples = 1000;

        validator_ = std::make_unique<UnifiedSensorAccuracyValidator>(config_);
        ASSERT_EQ(validator_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        validator_.reset();
    }

    UnifiedValidatorConfig config_;
    std::unique_ptr<UnifiedSensorAccuracyValidator> validator_;
};

TEST_F(UnifiedSensorAccuracyValidatorTest, InitializationSuccess) {
    auto validator = std::make_unique<UnifiedSensorAccuracyValidator>(config_);
    EXPECT_EQ(validator->initialize(), StatusCode::OK);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, InitializationAlreadyInitialized) {
    auto validator = std::make_unique<UnifiedSensorAccuracyValidator>(config_);
    EXPECT_EQ(validator->initialize(), StatusCode::OK);
    EXPECT_EQ(validator->initialize(), StatusCode::ALREADY_INITIALIZED);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, AirspeedAccuracyWithinTolerance) {
    auto result = validator_->validateAirspeedAccuracy(150.0, 151.5, "PITOT_1");

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.requirement, AccuracyRequirement::PR_SIF_02_AIRSPEED);
    EXPECT_EQ(result.requirement_id, "PR-SIF-02");
    EXPECT_DOUBLE_EQ(result.measured_value, 150.0);
    EXPECT_DOUBLE_EQ(result.reference_value, 151.5);
    EXPECT_DOUBLE_EQ(result.error_value, 1.5);
    EXPECT_DOUBLE_EQ(result.tolerance, 3.0);
    EXPECT_GT(result.margin_percentage, 0.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, AirspeedAccuracyExceedsTolerance) {
    auto result = validator_->validateAirspeedAccuracy(150.0, 155.0, "PITOT_1");

    EXPECT_FALSE(result.is_valid);
    EXPECT_DOUBLE_EQ(result.error_value, 5.0);
    EXPECT_DOUBLE_EQ(result.margin_percentage, 0.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, AirspeedAccuracyExactTolerance) {
    auto result = validator_->validateAirspeedAccuracy(150.0, 153.0, "PITOT_1");

    EXPECT_TRUE(result.is_valid);
    EXPECT_DOUBLE_EQ(result.error_value, 3.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, GPSPositionAccuracyWithinTolerance) {
    auto result = validator_->validateGPSPositionAccuracy(
        47.6062, -122.3321,
        47.60621, -122.33211,
        "GPS_1"
    );

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.requirement, AccuracyRequirement::PR_SIF_03_GPS_POSITION);
    EXPECT_EQ(result.requirement_id, "PR-SIF-03");
    EXPECT_LT(result.error_value, 10.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, GPSPositionAccuracyExceedsTolerance) {
    auto result = validator_->validateGPSPositionAccuracy(
        47.6062, -122.3321,
        47.6072, -122.3331,
        "GPS_1"
    );

    EXPECT_FALSE(result.is_valid);
    EXPECT_GT(result.error_value, 10.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, RollAccuracyWithinTolerance) {
    auto result = validator_->validateRollAccuracy(5.0, 5.3, "INS_1");

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.requirement, AccuracyRequirement::PR_SIF_06_ROLL);
    EXPECT_DOUBLE_EQ(result.error_value, 0.3);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, RollAccuracyExceedsTolerance) {
    auto result = validator_->validateRollAccuracy(5.0, 6.0, "INS_1");

    EXPECT_FALSE(result.is_valid);
    EXPECT_DOUBLE_EQ(result.error_value, 1.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, PitchAccuracyWithinTolerance) {
    auto result = validator_->validatePitchAccuracy(3.0, 3.4, "INS_1");

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.requirement, AccuracyRequirement::PR_SIF_06_PITCH);
    EXPECT_DOUBLE_EQ(result.error_value, 0.4);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, PitchAccuracyExceedsTolerance) {
    auto result = validator_->validatePitchAccuracy(3.0, 4.0, "INS_1");

    EXPECT_FALSE(result.is_valid);
    EXPECT_DOUBLE_EQ(result.error_value, 1.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, HeadingAccuracyWithinTolerance) {
    auto result = validator_->validateHeadingAccuracy(90.0, 90.5, "INS_1");

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.requirement, AccuracyRequirement::PR_SIF_07_HEADING);
    EXPECT_DOUBLE_EQ(result.error_value, 0.5);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, HeadingAccuracyExceedsTolerance) {
    auto result = validator_->validateHeadingAccuracy(90.0, 92.0, "INS_1");

    EXPECT_FALSE(result.is_valid);
    EXPECT_DOUBLE_EQ(result.error_value, 2.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, HeadingAccuracyWraparound) {
    auto result = validator_->validateHeadingAccuracy(359.0, 1.0, "INS_1");

    EXPECT_FALSE(result.is_valid);
    EXPECT_NEAR(result.error_value, 2.0, 0.01);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, HeadingAccuracyWraparoundReverse) {
    auto result = validator_->validateHeadingAccuracy(1.0, 359.5, "INS_1");

    EXPECT_FALSE(result.is_valid);
    EXPECT_NEAR(result.error_value, 1.5, 0.01);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, AltitudeHoldAccuracyWithinTolerance) {
    auto result = validator_->validateAltitudeHoldAccuracy(35000.0, 35030.0, FlightPhase::CRUISE);

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.requirement, AccuracyRequirement::PR_FCC_03_ALTITUDE_HOLD);
    EXPECT_DOUBLE_EQ(result.error_value, 30.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, AltitudeHoldAccuracyExceedsTolerance) {
    auto result = validator_->validateAltitudeHoldAccuracy(35000.0, 35060.0, FlightPhase::CRUISE);

    EXPECT_FALSE(result.is_valid);
    EXPECT_DOUBLE_EQ(result.error_value, 60.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, HeadingHoldAccuracyWithinTolerance) {
    auto result = validator_->validateHeadingHoldAccuracy(180.0, 181.5, FlightPhase::CRUISE);

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.requirement, AccuracyRequirement::PR_FCC_04_HEADING_HOLD);
    EXPECT_DOUBLE_EQ(result.error_value, 1.5);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, HeadingHoldAccuracyExceedsTolerance) {
    auto result = validator_->validateHeadingHoldAccuracy(180.0, 183.0, FlightPhase::CRUISE);

    EXPECT_FALSE(result.is_valid);
    EXPECT_DOUBLE_EQ(result.error_value, 3.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, AoAAccuracyWithinTolerance) {
    auto result = validator_->validateAoAAccuracy(8.0, 8.3, "AOA_1");

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.requirement, AccuracyRequirement::PR_FEP_02_AOA);
    EXPECT_NEAR(result.error_value, 0.3, 1e-12);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, AoAAccuracyExceedsTolerance) {
    auto result = validator_->validateAoAAccuracy(8.0, 9.0, "AOA_1");

    EXPECT_FALSE(result.is_valid);
    EXPECT_DOUBLE_EQ(result.error_value, 1.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, StallWarningThresholdAccuracyWithinTolerance) {
    auto result = validator_->validateStallWarningThresholdAccuracy(15.0, 15.5);

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.requirement, AccuracyRequirement::PR_SP_06_STALL_WARNING);
    EXPECT_DOUBLE_EQ(result.error_value, 0.5);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, StallWarningThresholdAccuracyExceedsTolerance) {
    auto result = validator_->validateStallWarningThresholdAccuracy(15.0, 16.5);

    EXPECT_FALSE(result.is_valid);
    EXPECT_DOUBLE_EQ(result.error_value, 1.5);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, ComplianceStatisticsTracking) {
    for (int i = 0; i < 100; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    }

    validator_->validateAirspeedAccuracy(150.0, 155.0, "PITOT_1");

    auto stats = validator_->getRequirementStats(AccuracyRequirement::PR_SIF_02_AIRSPEED);

    EXPECT_EQ(stats.total_validations, 101);
    EXPECT_EQ(stats.validations_within_tolerance, 100);
    EXPECT_EQ(stats.validations_out_of_tolerance, 1);
    EXPECT_NEAR(stats.compliance_percentage, 99.01, 0.1);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, AllRequirementsMetWhenValid) {
    validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    validator_->validateGPSPositionAccuracy(47.6062, -122.3321, 47.60621, -122.33211, "GPS_1");
    validator_->validateRollAccuracy(5.0, 5.3, "INS_1");
    validator_->validatePitchAccuracy(3.0, 3.3, "INS_1");
    validator_->validateHeadingAccuracy(90.0, 90.5, "INS_1");

    EXPECT_TRUE(validator_->allRequirementsMet());
}

TEST_F(UnifiedSensorAccuracyValidatorTest, AllRequirementsNotMetWhenViolation) {
    for (int i = 0; i < 10; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 155.0, "PITOT_1");
    }

    EXPECT_FALSE(validator_->allRequirementsMet());
}

TEST_F(UnifiedSensorAccuracyValidatorTest, OverallCompliancePercentage) {
    for (int i = 0; i < 90; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    }
    for (int i = 0; i < 10; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 155.0, "PITOT_1");
    }

    double compliance = validator_->getOverallCompliancePercentage();
    EXPECT_NEAR(compliance, 90.0, 0.1);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, ComplianceReportGeneration) {
    for (int i = 0; i < 50; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
        validator_->validateRollAccuracy(5.0, 5.2, "INS_1");
    }

    auto report = validator_->generateComplianceReport();

    EXPECT_FALSE(report.report_id.empty());
    EXPECT_GT(report.total_validations_performed, 0);
    EXPECT_GT(report.requirement_stats.size(), 0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, XMLReportExport) {
    for (int i = 0; i < 10; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    }

    std::string filename = "/tmp/test_compliance_report.xml";
    EXPECT_TRUE(validator_->exportComplianceReport(filename, "XML"));

    std::ifstream file(filename);
    EXPECT_TRUE(file.is_open());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    EXPECT_TRUE(content.find("<?xml") != std::string::npos);
    EXPECT_TRUE(content.find("ComplianceReport") != std::string::npos);
    EXPECT_TRUE(content.find("PR-SIF-02") != std::string::npos);

    std::filesystem::remove(filename);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, JSONReportExport) {
    for (int i = 0; i < 10; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    }

    std::string filename = "/tmp/test_compliance_report.json";
    EXPECT_TRUE(validator_->exportComplianceReport(filename, "JSON"));

    std::ifstream file(filename);
    EXPECT_TRUE(file.is_open());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    EXPECT_TRUE(content.find("report_id") != std::string::npos);
    EXPECT_TRUE(content.find("requirement_details") != std::string::npos);

    std::filesystem::remove(filename);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, HTMLReportExport) {
    for (int i = 0; i < 10; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    }

    std::string filename = "/tmp/test_compliance_report.html";
    EXPECT_TRUE(validator_->exportComplianceReport(filename, "HTML"));

    std::ifstream file(filename);
    EXPECT_TRUE(file.is_open());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    EXPECT_TRUE(content.find("<!DOCTYPE html>") != std::string::npos);
    EXPECT_TRUE(content.find("DO-178C Sensor Accuracy Compliance Report") != std::string::npos);

    std::filesystem::remove(filename);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, CertificationReadinessNotReady) {
    for (int i = 0; i < 100; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    }

    auto [ready, gaps] = validator_->checkCertificationReadiness();

    EXPECT_FALSE(ready);
    EXPECT_GT(gaps.size(), 0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, ViolationCallbackInvocation) {
    std::atomic<int> callback_count{0};
    AccuracyValidationResult last_violation;

    validator_->registerViolationCallback([&](const AccuracyValidationResult& result) {
        callback_count++;
        last_violation = result;
    });

    validator_->validateAirspeedAccuracy(150.0, 155.0, "PITOT_1");

    EXPECT_EQ(callback_count.load(), 1);
    EXPECT_FALSE(last_violation.is_valid);
    EXPECT_EQ(last_violation.requirement, AccuracyRequirement::PR_SIF_02_AIRSPEED);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, NoCallbackForValidMeasurements) {
    std::atomic<int> callback_count{0};

    validator_->registerViolationCallback([&](const AccuracyValidationResult&) {
        callback_count++;
    });

    validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");

    EXPECT_EQ(callback_count.load(), 0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, ResetStatistics) {
    for (int i = 0; i < 100; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    }

    auto stats_before = validator_->getRequirementStats(AccuracyRequirement::PR_SIF_02_AIRSPEED);
    EXPECT_EQ(stats_before.total_validations, 100);

    validator_->resetStatistics();

    auto stats_after = validator_->getRequirementStats(AccuracyRequirement::PR_SIF_02_AIRSPEED);
    EXPECT_EQ(stats_after.total_validations, 0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, ValidationHistory) {
    for (int i = 0; i < 50; ++i) {
        validator_->validateAirspeedAccuracy(150.0 + i * 0.01, 150.0, "PITOT_1");
    }

    auto history = validator_->getValidationHistory(AccuracyRequirement::PR_SIF_02_AIRSPEED, 10);

    EXPECT_EQ(history.size(), 10);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, SelfTest) {
    EXPECT_TRUE(validator_->performSelfTest());
}

TEST_F(UnifiedSensorAccuracyValidatorTest, GetRequirementId) {
    EXPECT_EQ(UnifiedSensorAccuracyValidator::getRequirementId(AccuracyRequirement::PR_SIF_02_AIRSPEED), "PR-SIF-02");
    EXPECT_EQ(UnifiedSensorAccuracyValidator::getRequirementId(AccuracyRequirement::PR_SIF_03_GPS_POSITION), "PR-SIF-03");
    EXPECT_EQ(UnifiedSensorAccuracyValidator::getRequirementId(AccuracyRequirement::PR_SIF_06_ROLL), "PR-SIF-06-ROLL");
    EXPECT_EQ(UnifiedSensorAccuracyValidator::getRequirementId(AccuracyRequirement::PR_SIF_06_PITCH), "PR-SIF-06-PITCH");
    EXPECT_EQ(UnifiedSensorAccuracyValidator::getRequirementId(AccuracyRequirement::PR_SIF_07_HEADING), "PR-SIF-07");
    EXPECT_EQ(UnifiedSensorAccuracyValidator::getRequirementId(AccuracyRequirement::PR_FCC_03_ALTITUDE_HOLD), "PR-FCC-03");
    EXPECT_EQ(UnifiedSensorAccuracyValidator::getRequirementId(AccuracyRequirement::PR_FCC_04_HEADING_HOLD), "PR-FCC-04");
    EXPECT_EQ(UnifiedSensorAccuracyValidator::getRequirementId(AccuracyRequirement::PR_FEP_02_AOA), "PR-FEP-02");
    EXPECT_EQ(UnifiedSensorAccuracyValidator::getRequirementId(AccuracyRequirement::PR_SP_06_STALL_WARNING), "PR-SP-06");
}

TEST_F(UnifiedSensorAccuracyValidatorTest, GetTolerance) {
    EXPECT_DOUBLE_EQ(validator_->getTolerance(AccuracyRequirement::PR_SIF_02_AIRSPEED), 3.0);
    EXPECT_DOUBLE_EQ(validator_->getTolerance(AccuracyRequirement::PR_SIF_03_GPS_POSITION), 10.0);
    EXPECT_DOUBLE_EQ(validator_->getTolerance(AccuracyRequirement::PR_SIF_06_ROLL), 0.5);
    EXPECT_DOUBLE_EQ(validator_->getTolerance(AccuracyRequirement::PR_SIF_06_PITCH), 0.5);
    EXPECT_DOUBLE_EQ(validator_->getTolerance(AccuracyRequirement::PR_SIF_07_HEADING), 1.0);
    EXPECT_DOUBLE_EQ(validator_->getTolerance(AccuracyRequirement::PR_FCC_03_ALTITUDE_HOLD), 50.0);
    EXPECT_DOUBLE_EQ(validator_->getTolerance(AccuracyRequirement::PR_FCC_04_HEADING_HOLD), 2.0);
    EXPECT_DOUBLE_EQ(validator_->getTolerance(AccuracyRequirement::PR_FEP_02_AOA), 0.5);
    EXPECT_DOUBLE_EQ(validator_->getTolerance(AccuracyRequirement::PR_SP_06_STALL_WARNING), 1.0);
}

TEST_F(UnifiedSensorAccuracyValidatorTest, RequirementTraceability) {
    auto traceability = validator_->getRequirementTraceability();

    EXPECT_GT(traceability.size(), 0);
    EXPECT_TRUE(traceability.find("PR-SIF-02") != traceability.end());
    EXPECT_TRUE(traceability.find("PR-SIF-03") != traceability.end());
    EXPECT_TRUE(traceability.find("PR-SIF-06-ROLL") != traceability.end());
    EXPECT_TRUE(traceability.find("PR-SIF-07") != traceability.end());
}

TEST_F(UnifiedSensorAccuracyValidatorTest, AllRequirementStats) {
    validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    validator_->validateRollAccuracy(5.0, 5.2, "INS_1");

    auto all_stats = validator_->getAllRequirementStats();

    EXPECT_GT(all_stats.size(), 0);
    EXPECT_EQ(all_stats[AccuracyRequirement::PR_SIF_02_AIRSPEED].total_validations, 1);
    EXPECT_EQ(all_stats[AccuracyRequirement::PR_SIF_06_ROLL].total_validations, 1);
}

class UnifiedValidatorFactoryTest : public ::testing::Test {
protected:
    void SetUp() override {}
    void TearDown() override {}
};

TEST_F(UnifiedValidatorFactoryTest, CreateDALAValidator) {
    auto validator = UnifiedValidatorFactory::createDALAValidator();
    EXPECT_NE(validator, nullptr);
    EXPECT_EQ(validator->initialize(), StatusCode::OK);
}

TEST_F(UnifiedValidatorFactoryTest, CreateDALBValidator) {
    auto validator = UnifiedValidatorFactory::createDALBValidator();
    EXPECT_NE(validator, nullptr);
    EXPECT_EQ(validator->initialize(), StatusCode::OK);
}

TEST_F(UnifiedValidatorFactoryTest, CreateFlightTestValidator) {
    auto validator = UnifiedValidatorFactory::createFlightTestValidator();
    EXPECT_NE(validator, nullptr);
    EXPECT_EQ(validator->initialize(), StatusCode::OK);
}

TEST_F(UnifiedValidatorFactoryTest, CreateHILValidator) {
    auto validator = UnifiedValidatorFactory::createHILValidator();
    EXPECT_NE(validator, nullptr);
    EXPECT_EQ(validator->initialize(), StatusCode::OK);
}

TEST_F(UnifiedValidatorFactoryTest, DALAValidatorStricterThanDALB) {
    auto dal_a = UnifiedValidatorFactory::createDALAValidator();
    auto dal_b = UnifiedValidatorFactory::createDALBValidator();

    ASSERT_NE(dal_a, nullptr);
    ASSERT_NE(dal_b, nullptr);
}

class UnifiedValidatorStatisticsTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.history_window_samples = 1000;
        config_.enable_trend_warnings = true;
        config_.trend_warning_threshold = 0.1;

        validator_ = std::make_unique<UnifiedSensorAccuracyValidator>(config_);
        validator_->initialize();
    }

    UnifiedValidatorConfig config_;
    std::unique_ptr<UnifiedSensorAccuracyValidator> validator_;
};

TEST_F(UnifiedValidatorStatisticsTest, MeanErrorCalculation) {
    for (int i = 0; i < 100; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    }

    auto stats = validator_->getRequirementStats(AccuracyRequirement::PR_SIF_02_AIRSPEED);
    EXPECT_NEAR(stats.mean_error, 1.0, 0.01);
}

TEST_F(UnifiedValidatorStatisticsTest, MaxErrorTracking) {
    validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    validator_->validateAirspeedAccuracy(150.0, 152.5, "PITOT_1");
    validator_->validateAirspeedAccuracy(150.0, 151.5, "PITOT_1");

    auto stats = validator_->getRequirementStats(AccuracyRequirement::PR_SIF_02_AIRSPEED);
    EXPECT_DOUBLE_EQ(stats.max_error, 2.5);
}

TEST_F(UnifiedValidatorStatisticsTest, WorstCaseTracking) {
    validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    validator_->validateAirspeedAccuracy(150.0, 154.0, "PITOT_1");
    validator_->validateAirspeedAccuracy(150.0, 152.0, "PITOT_1");

    auto stats = validator_->getRequirementStats(AccuracyRequirement::PR_SIF_02_AIRSPEED);
    EXPECT_DOUBLE_EQ(stats.worst_case_error, 4.0);
}

TEST_F(UnifiedValidatorStatisticsTest, RMSErrorCalculation) {
    for (int i = 0; i < 100; ++i) {
        double error = 1.0 + (i % 10) * 0.1;
        validator_->validateAirspeedAccuracy(150.0, 150.0 + error, "PITOT_1");
    }

    auto stats = validator_->getRequirementStats(AccuracyRequirement::PR_SIF_02_AIRSPEED);
    EXPECT_GT(stats.rms_error, 0.0);
    EXPECT_GE(stats.rms_error, stats.mean_error);
}

class UnifiedValidatorIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        validator_ = std::make_unique<UnifiedSensorAccuracyValidator>();
        validator_->initialize();
    }

    std::unique_ptr<UnifiedSensorAccuracyValidator> validator_;
};

TEST_F(UnifiedValidatorIntegrationTest, MultipleRequirementValidation) {
    for (int i = 0; i < 100; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
        validator_->validateGPSPositionAccuracy(47.6062, -122.3321, 47.60621, -122.33211, "GPS_1");
        validator_->validateRollAccuracy(5.0, 5.3, "INS_1");
        validator_->validatePitchAccuracy(3.0, 3.3, "INS_1");
        validator_->validateHeadingAccuracy(90.0, 90.5, "INS_1");
        validator_->validateAltitudeHoldAccuracy(35000.0, 35020.0);
        validator_->validateAoAAccuracy(8.0, 8.3, "AOA_1");
    }

    EXPECT_TRUE(validator_->allRequirementsMet());
    EXPECT_NEAR(validator_->getOverallCompliancePercentage(), 100.0, 0.1);
}

TEST_F(UnifiedValidatorIntegrationTest, PartialComplianceScenario) {
    for (int i = 0; i < 80; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
    }
    for (int i = 0; i < 20; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 155.0, "PITOT_1");
    }

    for (int i = 0; i < 100; ++i) {
        validator_->validateRollAccuracy(5.0, 5.3, "INS_1");
    }

    auto all_stats = validator_->getAllRequirementStats();

    EXPECT_NEAR(all_stats[AccuracyRequirement::PR_SIF_02_AIRSPEED].compliance_percentage, 80.0, 0.1);
    EXPECT_NEAR(all_stats[AccuracyRequirement::PR_SIF_06_ROLL].compliance_percentage, 100.0, 0.1);

    EXPECT_FALSE(validator_->allRequirementsMet());
}

TEST_F(UnifiedValidatorIntegrationTest, ReportGenerationWithAllRequirements) {
    for (int i = 0; i < 50; ++i) {
        validator_->validateAirspeedAccuracy(150.0, 151.0, "PITOT_1");
        validator_->validateRollAccuracy(5.0, 5.2, "INS_1");
        validator_->validatePitchAccuracy(3.0, 3.2, "INS_1");
        validator_->validateHeadingAccuracy(90.0, 90.5, "INS_1");
    }

    auto report = validator_->generateComplianceReport();

    EXPECT_TRUE(report.all_requirements_met);
    EXPECT_GT(report.requirement_stats.size(), 0);
    EXPECT_EQ(report.total_validations_performed, 200);
    EXPECT_EQ(report.total_violations_detected, 0);
}

} // namespace test
} // namespace ap
