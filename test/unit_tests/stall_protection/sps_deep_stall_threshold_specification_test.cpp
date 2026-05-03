#include <gtest/gtest.h>
#include "sps_deep_stall_threshold_specification.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include <cmath>

namespace ap {
namespace test {

class DeepStallThresholdSpecificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        specification_ = std::make_unique<DeepStallThresholdSpecification>();
    }

    void TearDown() override {
        specification_.reset();
    }

    std::unique_ptr<DeepStallThresholdSpecification> specification_;
};

TEST_F(DeepStallThresholdSpecificationTest, DefaultInitialization) {
    EXPECT_TRUE(specification_->isEnabled());
    EXPECT_EQ(specification_->getAdaptiveMode(), DeepStallAdaptiveMode::FIXED);
    EXPECT_EQ(specification_->getCertificationLevel(), CertificationLevel::DAL_A);

    DeepStallThresholdParameters params = specification_->getBaseThresholds();
    EXPECT_DOUBLE_EQ(params.pitch_threshold_deg, 30.0);
    EXPECT_DOUBLE_EQ(params.recovery_pitch_rate_deg_sec, -5.0);
    EXPECT_DOUBLE_EQ(params.pitch_rate_detection_threshold_deg_sec, -2.0);
    EXPECT_DOUBLE_EQ(params.airspeed_threshold_kts, 150.0);
}

TEST_F(DeepStallThresholdSpecificationTest, ConfigureCustomThresholds) {
    DeepStallThresholdParameters custom;
    custom.pitch_threshold_deg = 25.0;
    custom.pitch_threshold_tolerance_deg = 3.0;
    custom.recovery_pitch_rate_deg_sec = -6.0;
    custom.recovery_rate_tolerance_deg_sec = 1.5;
    custom.pitch_rate_detection_threshold_deg_sec = -3.0;
    custom.airspeed_threshold_kts = 140.0;
    custom.elevator_effectiveness_threshold = 0.25;

    EXPECT_TRUE(specification_->configureThresholds(custom));

    DeepStallThresholdParameters result = specification_->getBaseThresholds();
    EXPECT_DOUBLE_EQ(result.pitch_threshold_deg, 25.0);
    EXPECT_DOUBLE_EQ(result.recovery_pitch_rate_deg_sec, -6.0);
    EXPECT_DOUBLE_EQ(result.pitch_rate_detection_threshold_deg_sec, -3.0);
    EXPECT_DOUBLE_EQ(result.airspeed_threshold_kts, 140.0);
}

TEST_F(DeepStallThresholdSpecificationTest, ConfigureInvalidThresholdsRejected) {
    DeepStallThresholdParameters invalid;
    invalid.pitch_threshold_deg = -10.0;
    invalid.recovery_pitch_rate_deg_sec = 5.0;
    invalid.airspeed_threshold_kts = -50.0;

    EXPECT_FALSE(specification_->configureThresholds(invalid));
}

TEST_F(DeepStallThresholdSpecificationTest, ConfigureConventionalTTailVariant) {
    EXPECT_TRUE(specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL));

    DeepStallThresholdParameters params = specification_->getBaseThresholds();
    EXPECT_DOUBLE_EQ(params.pitch_threshold_deg, TTailThresholdConstants::CONVENTIONAL_PITCH_THRESHOLD_DEG);
    EXPECT_DOUBLE_EQ(params.recovery_pitch_rate_deg_sec, TTailThresholdConstants::CONVENTIONAL_RECOVERY_RATE_DEG_SEC);
    EXPECT_DOUBLE_EQ(params.airspeed_threshold_kts, TTailThresholdConstants::CONVENTIONAL_AIRSPEED_THRESHOLD_KTS);
}

TEST_F(DeepStallThresholdSpecificationTest, ConfigureHighTTailVariant) {
    EXPECT_TRUE(specification_->configureForVariant(TTailVariant::HIGH_T_TAIL));

    DeepStallThresholdParameters params = specification_->getBaseThresholds();
    EXPECT_DOUBLE_EQ(params.pitch_threshold_deg, TTailThresholdConstants::HIGH_T_PITCH_THRESHOLD_DEG);
    EXPECT_DOUBLE_EQ(params.recovery_pitch_rate_deg_sec, TTailThresholdConstants::HIGH_T_RECOVERY_RATE_DEG_SEC);
}

TEST_F(DeepStallThresholdSpecificationTest, ConfigureStrakeVariant) {
    EXPECT_TRUE(specification_->configureForVariant(TTailVariant::T_TAIL_WITH_STRAKE));

    DeepStallThresholdParameters params = specification_->getBaseThresholds();
    EXPECT_DOUBLE_EQ(params.pitch_threshold_deg, TTailThresholdConstants::STRAKE_PITCH_THRESHOLD_DEG);
    EXPECT_DOUBLE_EQ(params.recovery_pitch_rate_deg_sec, TTailThresholdConstants::STRAKE_RECOVERY_RATE_DEG_SEC);
}

TEST_F(DeepStallThresholdSpecificationTest, CustomVariantNotConfigurable) {
    EXPECT_FALSE(specification_->configureForVariant(TTailVariant::CUSTOM));
}

TEST_F(DeepStallThresholdSpecificationTest, AdaptiveModeSettings) {
    specification_->setAdaptiveMode(DeepStallAdaptiveMode::FULLY_ADAPTIVE);
    EXPECT_EQ(specification_->getAdaptiveMode(), DeepStallAdaptiveMode::FULLY_ADAPTIVE);

    specification_->setAdaptiveMode(DeepStallAdaptiveMode::ALTITUDE_ADAPTIVE);
    EXPECT_EQ(specification_->getAdaptiveMode(), DeepStallAdaptiveMode::ALTITUDE_ADAPTIVE);
}

TEST_F(DeepStallThresholdSpecificationTest, AdaptiveFactorsUpdate) {
    specification_->setAdaptiveMode(DeepStallAdaptiveMode::FULLY_ADAPTIVE);
    specification_->updateAdaptiveFactors(
        20000.0,
        -15.0,
        0.8,
        0.30,
        0.0);

    AdaptiveAdjustmentFactors factors = specification_->getAdaptiveFactors();

    EXPECT_GT(factors.altitude_factor, 1.0);
    EXPECT_NE(factors.temperature_factor, 1.0);
    EXPECT_NE(factors.weight_factor, 1.0);
    EXPECT_GT(factors.combined_factor(), 0.0);
}

TEST_F(DeepStallThresholdSpecificationTest, EffectiveThresholdsWithAdaptation) {
    specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL);
    specification_->setAdaptiveMode(DeepStallAdaptiveMode::ALTITUDE_ADAPTIVE);

    specification_->updateAdaptiveFactors(30000.0, -30.0, 0.7, 0.25, 0.0);

    DeepStallThresholdParameters base = specification_->getBaseThresholds();
    DeepStallThresholdParameters effective = specification_->getEffectiveThresholds();

    EXPECT_NE(effective.pitch_threshold_deg, base.pitch_threshold_deg);
    EXPECT_NE(effective.airspeed_threshold_kts, base.airspeed_threshold_kts);
}

TEST_F(DeepStallThresholdSpecificationTest, FixedModeNoAdaptation) {
    specification_->setAdaptiveMode(DeepStallAdaptiveMode::FIXED);
    specification_->updateAdaptiveFactors(30000.0, -30.0, 0.7, 0.25, 0.0);

    DeepStallThresholdParameters base = specification_->getBaseThresholds();
    DeepStallThresholdParameters effective = specification_->getEffectiveThresholds();

    EXPECT_DOUBLE_EQ(effective.pitch_threshold_deg, base.pitch_threshold_deg);
    EXPECT_DOUBLE_EQ(effective.airspeed_threshold_kts, base.airspeed_threshold_kts);
}

TEST_F(DeepStallThresholdSpecificationTest, EvaluateDeepStallNotDetected) {
    specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL);

    DeepStallDetectionResult result = specification_->evaluateDeepStall(
        10.0,
        -3.0,
        200.0,
        8.0,
        15.0,
        false);

    EXPECT_FALSE(result.deep_stall_detected);
    EXPECT_FALSE(result.pitch_criterion_met);
    EXPECT_FALSE(result.airspeed_criterion_met);
}

TEST_F(DeepStallThresholdSpecificationTest, EvaluateDeepStallDetected) {
    specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL);

    DeepStallDetectionResult result = specification_->evaluateDeepStall(
        35.0,
        -0.5,
        130.0,
        12.0,
        15.0,
        true);

    EXPECT_TRUE(result.deep_stall_detected);
    EXPECT_TRUE(result.pitch_criterion_met);
    EXPECT_TRUE(result.pitch_rate_criterion_met);
    EXPECT_TRUE(result.airspeed_criterion_met);
    EXPECT_GT(result.severity_factor, 0.0);
}

TEST_F(DeepStallThresholdSpecificationTest, DeepStallRequiresAlreadyStalled) {
    specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL);

    DeepStallDetectionResult result = specification_->evaluateDeepStall(
        35.0,
        -0.5,
        130.0,
        12.0,
        15.0,
        false);

    EXPECT_FALSE(result.deep_stall_detected);
    EXPECT_TRUE(result.pitch_criterion_met);
    EXPECT_FALSE(result.already_stalled);
}

TEST_F(DeepStallThresholdSpecificationTest, RecoveryGuidanceEmergency) {
    specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL);

    DeepStallDetectionResult detection = specification_->evaluateDeepStall(
        40.0,
        0.5,
        120.0,
        14.0,
        15.0,
        true);

    EXPECT_TRUE(detection.deep_stall_detected);

    DeepStallRecoveryGuidance guidance =
        specification_->computeRecoveryGuidance(detection, 0.5);

    EXPECT_GE(guidance.elevator_command, 0.8);
    EXPECT_LE(guidance.throttle_command, 0.3);
    EXPECT_TRUE(guidance.power_reduction_required);
    EXPECT_LT(guidance.target_pitch_rate_deg_sec, 0.0);
}

TEST_F(DeepStallThresholdSpecificationTest, RecoveryGuidanceNoDeepStall) {
    DeepStallDetectionResult no_deep_stall;
    no_deep_stall.deep_stall_detected = false;

    DeepStallRecoveryGuidance guidance =
        specification_->computeRecoveryGuidance(no_deep_stall, -2.0);

    EXPECT_DOUBLE_EQ(guidance.elevator_command, 0.0);
    EXPECT_DOUBLE_EQ(guidance.throttle_command, 1.0);
    EXPECT_FALSE(guidance.full_nose_down_required);
}

TEST_F(DeepStallThresholdSpecificationTest, PitchThresholdMarginCalculation) {
    specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL);

    double margin_positive = specification_->getPitchThresholdMargin(20.0);
    EXPECT_DOUBLE_EQ(margin_positive, 10.0);

    double margin_negative = specification_->getPitchThresholdMargin(35.0);
    EXPECT_DOUBLE_EQ(margin_negative, -5.0);
}

TEST_F(DeepStallThresholdSpecificationTest, AirspeedThresholdMarginCalculation) {
    specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL);

    double margin_positive = specification_->getAirspeedThresholdMargin(170.0);
    EXPECT_DOUBLE_EQ(margin_positive, 20.0);

    double margin_negative = specification_->getAirspeedThresholdMargin(130.0);
    EXPECT_DOUBLE_EQ(margin_negative, -20.0);
}

TEST_F(DeepStallThresholdSpecificationTest, ThresholdCheckMethods) {
    specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL);

    EXPECT_FALSE(specification_->isPitchThresholdExceeded(25.0));
    EXPECT_TRUE(specification_->isPitchThresholdExceeded(35.0));

    EXPECT_FALSE(specification_->isPitchRateInsufficient(-5.0));
    EXPECT_TRUE(specification_->isPitchRateInsufficient(-1.0));

    EXPECT_FALSE(specification_->isAirspeedBelowThreshold(160.0));
    EXPECT_TRUE(specification_->isAirspeedBelowThreshold(140.0));
}

TEST_F(DeepStallThresholdSpecificationTest, StatisticsTracking) {
    specification_->resetStatistics();

    specification_->evaluateDeepStall(10.0, -3.0, 200.0, 8.0, 15.0, false);
    specification_->evaluateDeepStall(35.0, -0.5, 130.0, 12.0, 15.0, true);
    specification_->evaluateDeepStall(20.0, -2.5, 180.0, 10.0, 15.0, false);

    DeepStallThresholdStatistics stats = specification_->getStatistics();

    EXPECT_EQ(stats.total_evaluations, 3u);
    EXPECT_EQ(stats.detection_count, 1u);
    EXPECT_GT(stats.detection_rate_percent, 0.0);
}

TEST_F(DeepStallThresholdSpecificationTest, ValidationConfiguration) {
    DeepStallThresholdParameters valid;
    valid.pitch_threshold_deg = 28.0;
    valid.recovery_pitch_rate_deg_sec = -4.0;
    valid.pitch_rate_detection_threshold_deg_sec = -2.5;
    valid.airspeed_threshold_kts = 145.0;

    specification_->configureThresholds(valid);

    ThresholdValidationRecord record = specification_->validateConfiguration();

    EXPECT_TRUE(record.validation_passed);
    EXPECT_EQ(record.requirement_id, "DR-SP-01");
}

TEST_F(DeepStallThresholdSpecificationTest, CertificationReportGeneration) {
    specification_->configureForVariant(TTailVariant::HIGH_T_TAIL);
    specification_->setCertificationLevel(CertificationLevel::DAL_A);

    specification_->evaluateDeepStall(35.0, -0.5, 130.0, 12.0, 15.0, true);

    std::string report = specification_->generateCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("DR-SP-01"), std::string::npos);
    EXPECT_NE(report.find("DAL A"), std::string::npos);
    EXPECT_NE(report.find("High T-tail"), std::string::npos);
}

TEST_F(DeepStallThresholdSpecificationTest, EnableDisable) {
    EXPECT_TRUE(specification_->isEnabled());

    specification_->setEnabled(false);
    EXPECT_FALSE(specification_->isEnabled());

    specification_->setEnabled(true);
    EXPECT_TRUE(specification_->isEnabled());
}

TEST_F(DeepStallThresholdSpecificationTest, CertificationLevelSettings) {
    specification_->setCertificationLevel(CertificationLevel::DAL_B);
    EXPECT_EQ(specification_->getCertificationLevel(), CertificationLevel::DAL_B);

    specification_->setCertificationLevel(CertificationLevel::DAL_A);
    EXPECT_EQ(specification_->getCertificationLevel(), CertificationLevel::DAL_A);
}

TEST_F(DeepStallThresholdSpecificationTest, ValidationRecordsCollection) {
    DeepStallThresholdParameters params;
    params.pitch_threshold_deg = 28.0;
    params.recovery_pitch_rate_deg_sec = -4.5;
    params.pitch_rate_detection_threshold_deg_sec = -2.0;
    params.airspeed_threshold_kts = 145.0;

    specification_->configureThresholds(params);

    std::vector<ThresholdValidationRecord> records = specification_->getValidationRecords();
    EXPECT_GE(records.size(), 1u);
}

TEST_F(DeepStallThresholdSpecificationTest, SeverityFactorCalculation) {
    specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL);

    DeepStallDetectionResult mild = specification_->evaluateDeepStall(
        32.0, -1.5, 145.0, 11.0, 15.0, true);

    DeepStallDetectionResult severe = specification_->evaluateDeepStall(
        45.0, 1.0, 110.0, 16.0, 15.0, true);

    if (mild.deep_stall_detected && severe.deep_stall_detected) {
        EXPECT_GT(severe.severity_factor, mild.severity_factor);
    }
}

TEST_F(DeepStallThresholdSpecificationTest, RecoveryAggressivenessScaling) {
    specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL);

    DeepStallDetectionResult mild;
    mild.deep_stall_detected = true;
    mild.severity_factor = 0.2;
    mild.recommended_aggressiveness = RecoveryAggressiveness::CONSERVATIVE;

    DeepStallRecoveryGuidance mild_guidance =
        specification_->computeRecoveryGuidance(mild, -1.0);

    DeepStallDetectionResult severe;
    severe.deep_stall_detected = true;
    severe.severity_factor = 0.9;
    severe.recommended_aggressiveness = RecoveryAggressiveness::EMERGENCY;

    DeepStallRecoveryGuidance severe_guidance =
        specification_->computeRecoveryGuidance(severe, 0.5);

    EXPECT_GT(severe_guidance.elevator_command, mild_guidance.elevator_command);
    EXPECT_LT(severe_guidance.throttle_command, mild_guidance.throttle_command);
}

class StandardSPSDeepStallIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        AircraftConfiguration config;
        config.stall_params.base_stall_aoa_deg = 15.0;
        config.stall_params.warning_margin_deg = 5.0;
        config.stall_params.protection_margin_deg = 3.0;

        sps_ = std::make_unique<StandardSPS>(config, nullptr);
    }

    void TearDown() override {
        sps_.reset();
    }

    AircraftState createTestState() {
        AircraftState state;
        state.airspeed = 250.0;
        state.altitude = 10000.0;
        state.attitude.pitch = 5.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 90.0;
        state.angle_of_attack = 8.0;
        state.pitch_rate = 0.0;
        state.flap_position = 0.0;
        state.gear_down = false;
        state.timestamp = std::chrono::steady_clock::now();
        return state;
    }

    std::unique_ptr<StandardSPS> sps_;
};

TEST_F(StandardSPSDeepStallIntegrationTest, ConfigureDeepStallThresholds) {
    DeepStallThresholdParameters params;
    params.pitch_threshold_deg = 28.0;
    params.recovery_pitch_rate_deg_sec = -4.0;
    params.pitch_rate_detection_threshold_deg_sec = -2.5;
    params.airspeed_threshold_kts = 145.0;

    EXPECT_TRUE(sps_->configureDeepStallThresholds(params));

    DeepStallThresholdParameters effective = sps_->getEffectiveDeepStallThresholds();
    EXPECT_DOUBLE_EQ(effective.pitch_threshold_deg, 28.0);
    EXPECT_DOUBLE_EQ(effective.recovery_pitch_rate_deg_sec, -4.0);
}

TEST_F(StandardSPSDeepStallIntegrationTest, ConfigureForTTailVariant) {
    EXPECT_TRUE(sps_->configureForTTailVariant(TTailVariant::HIGH_T_TAIL));

    DeepStallThresholdParameters effective = sps_->getEffectiveDeepStallThresholds();
    EXPECT_DOUBLE_EQ(effective.pitch_threshold_deg, TTailThresholdConstants::HIGH_T_PITCH_THRESHOLD_DEG);
}

TEST_F(StandardSPSDeepStallIntegrationTest, AdaptiveModeSettings) {
    sps_->setDeepStallAdaptiveMode(DeepStallAdaptiveMode::FULLY_ADAPTIVE);
    EXPECT_EQ(sps_->getDeepStallAdaptiveMode(), DeepStallAdaptiveMode::FULLY_ADAPTIVE);
}

TEST_F(StandardSPSDeepStallIntegrationTest, UpdateAdaptiveFactors) {
    sps_->setDeepStallAdaptiveMode(DeepStallAdaptiveMode::FULLY_ADAPTIVE);
    sps_->updateDeepStallAdaptiveFactors(25000.0, -20.0, 0.75, 0.28, 0.1);

    DeepStallThresholdParameters base;
    base.pitch_threshold_deg = 30.0;
    sps_->configureDeepStallThresholds(base);

    DeepStallThresholdParameters effective = sps_->getEffectiveDeepStallThresholds();
    EXPECT_NE(effective.pitch_threshold_deg, base.pitch_threshold_deg);
}

TEST_F(StandardSPSDeepStallIntegrationTest, GetThresholdSpecification) {
    DeepStallThresholdSpecification* spec = sps_->getDeepStallThresholdSpecification();
    EXPECT_NE(spec, nullptr);

    const DeepStallThresholdSpecification* const_spec =
        static_cast<const StandardSPS*>(sps_.get())->getDeepStallThresholdSpecification();
    EXPECT_NE(const_spec, nullptr);
}

TEST_F(StandardSPSDeepStallIntegrationTest, DeepStallDetectionWithSpecification) {
    sps_->setTTailMode(true);
    sps_->configureForTTailVariant(TTailVariant::CONVENTIONAL_T_TAIL);

    AircraftState state = createTestState();
    state.attitude.pitch = 35.0;
    state.angle_of_attack = 14.0;
    state.pitch_rate = -0.5;
    state.airspeed = 130.0;

    sps_->update(state);

    DeepStallDetectionResult result = sps_->getDeepStallDetectionResult();

    EXPECT_TRUE(result.pitch_criterion_met);
    EXPECT_TRUE(result.airspeed_criterion_met);
    EXPECT_TRUE(result.pitch_rate_criterion_met);
}

TEST_F(StandardSPSDeepStallIntegrationTest, GenerateCertificationReport) {
    sps_->configureForTTailVariant(TTailVariant::HIGH_T_TAIL);

    std::string report = sps_->generateDeepStallCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("CERTIFICATION REPORT"), std::string::npos);
}

TEST_F(StandardSPSDeepStallIntegrationTest, TTailModeCheck) {
    EXPECT_FALSE(sps_->isTTailModeEnabled());

    sps_->setTTailMode(true);
    EXPECT_TRUE(sps_->isTTailModeEnabled());
}

TEST_F(StandardSPSDeepStallIntegrationTest, DeepStallProtectionCommandsUseSpecification) {
    sps_->setTTailMode(true);
    sps_->configureForTTailVariant(TTailVariant::CONVENTIONAL_T_TAIL);

    AircraftState state = createTestState();
    state.attitude.pitch = 38.0;
    state.angle_of_attack = 16.0;
    state.pitch_rate = 0.0;
    state.airspeed = 125.0;

    sps_->update(state);

    if (sps_->isDeepStallDetected()) {
        ControlCommands commands;
        commands.elevator = -0.3;
        commands.throttle = 1.0;

        ControlCommands protected_commands = sps_->protectCommands(commands);

        EXPECT_GT(protected_commands.elevator, 0.5);
        EXPECT_LT(protected_commands.throttle, 0.5);
    }
}

}  // namespace test
}  // namespace ap
