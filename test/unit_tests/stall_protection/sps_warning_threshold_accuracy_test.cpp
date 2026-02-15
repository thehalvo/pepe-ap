/**
 * @file sps_warning_threshold_accuracy_test.cpp
 * @brief Unit tests for SPS Warning Threshold Accuracy Validation per PR-SP-06
 *
 * This test file validates stall warning threshold accuracy of +/- 1 degree AOA
 * across varying flight conditions and configurations as required by PR-SP-06.
 *
 * DO-178C Verification Requirements:
 * - [VR-SP-03]: Tests shall verify measured angle-of-attack at warning onset versus
 *               actual stall angle-of-attack matches design margin
 *
 * Performance Requirements Verified:
 * - [PR-SP-06]: Stall warning threshold accuracy of +/- 1 degree AOA
 *
 * Safety Requirements Verified:
 * - [SR-SP-01]: Stall Protection logic shall be DO-178C DAL A
 *
 * DAL: A (catastrophic failure condition)
 */

#include "sps_warning_threshold_accuracy_validator.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <cmath>
#include <iostream>

namespace ap {
namespace test {

/**
 * @brief Test fixture for SPS Warning Threshold Accuracy validation
 */
class SPSWarningThresholdAccuracyTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        config_ = createTestConfiguration();

        // Create SPS
        sps_ = createSPS(config_);
        ASSERT_TRUE(sps_ != nullptr);

        // Initialize SPS
        StatusCode status = sps_->initialize();
        ASSERT_EQ(status, StatusCode::OK);

        // Create validator
        validator_ = std::make_unique<SPSWarningThresholdAccuracyValidator>(config_);
        validator_->setVerboseLogging(false);
    }

    void TearDown() override {
        sps_.reset();
        validator_.reset();
    }

    static AircraftConfiguration createTestConfiguration() {
        AircraftConfiguration config;
        config.stall_params.base_stall_aoa_deg = 14.0;
        config.stall_params.warning_margin_deg = 3.0;
        config.stall_params.protection_margin_deg = 1.5;
        return config;
    }

    SPSWarningThresholdAccuracyValidator::TestConfiguration createStandardTestConfig() {
        SPSWarningThresholdAccuracyValidator::TestConfiguration test_config;
        test_config.aoa_sweep_rate_deg_sec = 0.5;
        test_config.aoa_start_offset_deg = 5.0;
        test_config.stabilization_time_sec = 1.0;
        test_config.measurement_window_sec = 5.0;
        test_config.sample_rate_hz = 100.0;
        test_config.log_raw_data = false;
        test_config.test_name = "PR-SP-06_UnitTest";
        return test_config;
    }

    AircraftConfiguration config_;
    std::unique_ptr<StallProtectionSystem> sps_;
    std::unique_ptr<SPSWarningThresholdAccuracyValidator> validator_;
};

/**
 * @test Verify tolerance constant is defined correctly
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 */
TEST_F(SPSWarningThresholdAccuracyTest, ToleranceConstantDefinedCorrectly) {
    EXPECT_DOUBLE_EQ(
        SPSWarningThresholdAccuracyValidator::STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES,
        1.0);
}

/**
 * @test Validate warning threshold accuracy in clean configuration
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 * @requirement [VR-SP-03] Verify measured AoA at warning onset matches design margin
 */
TEST_F(SPSWarningThresholdAccuracyTest, CleanConfigurationThresholdAccuracy) {
    SPSWarningThresholdAccuracyValidator::FlightConfiguration clean_config;
    clean_config.flap_position_deg = 0.0;
    clean_config.gear_extended = false;
    clean_config.weight_fraction = 0.85;
    clean_config.cg_position_mac = 0.25;
    clean_config.config_name = "Clean";

    SPSWarningThresholdAccuracyValidator::FlightCondition standard_condition;
    standard_condition.altitude_ft = 10000.0;
    standard_condition.mach_number = 0.30;
    standard_condition.bank_angle_deg = 0.0;
    standard_condition.load_factor_g = 1.0;
    standard_condition.temperature_deviation_c = 0.0;
    standard_condition.condition_name = "Standard";

    auto test_config = createStandardTestConfig();

    auto result = validator_->validateAtTestPoint(
        sps_.get(), clean_config, standard_condition, test_config);

    // Verify warning activated
    EXPECT_TRUE(result.measurement.warning_activated)
        << "Stall warning should activate during AoA sweep";

    // Verify threshold error is within tolerance
    double tolerance = SPSWarningThresholdAccuracyValidator::
                      STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
    EXPECT_LE(std::abs(result.measurement.threshold_error_deg), tolerance)
        << "Threshold error " << result.measurement.threshold_error_deg
        << " deg exceeds +/- " << tolerance << " deg tolerance";

    // Verify requirement met
    EXPECT_TRUE(result.requirement_met)
        << "PR-SP-06 requirement not met: " << result.failure_reason;
}

/**
 * @test Validate warning threshold accuracy in landing configuration
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 */
TEST_F(SPSWarningThresholdAccuracyTest, LandingConfigurationThresholdAccuracy) {
    SPSWarningThresholdAccuracyValidator::FlightConfiguration landing_config;
    landing_config.flap_position_deg = 30.0;
    landing_config.gear_extended = true;
    landing_config.weight_fraction = 0.75;
    landing_config.cg_position_mac = 0.28;
    landing_config.config_name = "Landing_Flaps30";

    SPSWarningThresholdAccuracyValidator::FlightCondition approach_condition;
    approach_condition.altitude_ft = 3000.0;
    approach_condition.mach_number = 0.22;
    approach_condition.bank_angle_deg = 0.0;
    approach_condition.load_factor_g = 1.0;
    approach_condition.temperature_deviation_c = 0.0;
    approach_condition.condition_name = "Approach";

    auto test_config = createStandardTestConfig();

    auto result = validator_->validateAtTestPoint(
        sps_.get(), landing_config, approach_condition, test_config);

    EXPECT_TRUE(result.measurement.warning_activated)
        << "Stall warning should activate in landing configuration";

    double tolerance = SPSWarningThresholdAccuracyValidator::
                      STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
    EXPECT_LE(std::abs(result.measurement.threshold_error_deg), tolerance)
        << "Landing config threshold error exceeds tolerance";

    EXPECT_TRUE(result.requirement_met)
        << "PR-SP-06 not met in landing config: " << result.failure_reason;
}

/**
 * @test Validate warning threshold accuracy across all standard configurations
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 * @requirement [VR-SP-03] Verify measured AoA at warning onset matches design margin
 */
TEST_F(SPSWarningThresholdAccuracyTest, AllConfigurationsThresholdAccuracy) {
    auto test_config = createStandardTestConfig();
    test_config.test_name = "All_Configurations_Sweep";

    auto stats = validator_->validateAcrossConfigurations(sps_.get(), test_config);

    // Report results
    std::cout << "\n=== Configuration Sweep Results ===" << std::endl;
    std::cout << "Total test points: " << stats.total_test_points << std::endl;
    std::cout << "Compliant: " << stats.compliant_points << std::endl;
    std::cout << "Non-compliant: " << stats.non_compliant_points << std::endl;
    std::cout << "Mean error: " << stats.mean_threshold_error_deg << " deg" << std::endl;
    std::cout << "Max error: " << stats.max_threshold_error_deg << " deg" << std::endl;

    // Verify all configurations pass
    EXPECT_TRUE(stats.overall_compliant)
        << stats.non_compliant_points << " configurations failed PR-SP-06 requirement";

    // Verify 100% compliance
    EXPECT_EQ(stats.compliance_percentage, 100.0)
        << "Not all configurations meet +/- 1 deg tolerance";

    // Verify max error is within tolerance
    double tolerance = SPSWarningThresholdAccuracyValidator::
                      STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
    EXPECT_LE(stats.max_threshold_error_deg, tolerance)
        << "Maximum threshold error exceeds tolerance";
}

/**
 * @test Validate warning threshold accuracy across flight envelope
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 */
TEST_F(SPSWarningThresholdAccuracyTest, FlightEnvelopeThresholdAccuracy) {
    SPSWarningThresholdAccuracyValidator::FlightConfiguration clean_config;
    clean_config.flap_position_deg = 0.0;
    clean_config.gear_extended = false;
    clean_config.weight_fraction = 0.85;
    clean_config.cg_position_mac = 0.25;
    clean_config.config_name = "Clean";

    auto test_config = createStandardTestConfig();
    test_config.test_name = "Flight_Envelope_Sweep";

    auto stats = validator_->validateAcrossFlightEnvelope(
        sps_.get(), clean_config, test_config);

    std::cout << "\n=== Flight Envelope Sweep Results ===" << std::endl;
    std::cout << "Total conditions: " << stats.total_test_points << std::endl;
    std::cout << "Compliant: " << stats.compliant_points << std::endl;
    std::cout << "Mean error: " << stats.mean_threshold_error_deg << " deg" << std::endl;

    EXPECT_TRUE(stats.overall_compliant)
        << stats.non_compliant_points << " conditions failed PR-SP-06";

    double tolerance = SPSWarningThresholdAccuracyValidator::
                      STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
    EXPECT_LE(stats.max_threshold_error_deg, tolerance)
        << "Flight envelope max error exceeds tolerance";
}

/**
 * @test Validate warning threshold accuracy in banked turns
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 */
TEST_F(SPSWarningThresholdAccuracyTest, BankedTurnThresholdAccuracy) {
    SPSWarningThresholdAccuracyValidator::FlightConfiguration clean_config;
    clean_config.flap_position_deg = 0.0;
    clean_config.gear_extended = false;
    clean_config.weight_fraction = 0.85;
    clean_config.cg_position_mac = 0.25;
    clean_config.config_name = "Clean";

    // Test various bank angles
    std::vector<double> bank_angles = {15.0, 30.0, 45.0};

    auto test_config = createStandardTestConfig();

    for (double bank_angle : bank_angles) {
        SPSWarningThresholdAccuracyValidator::FlightCondition banked_condition;
        banked_condition.altitude_ft = 10000.0;
        banked_condition.mach_number = 0.30;
        banked_condition.bank_angle_deg = bank_angle;
        // Load factor = 1/cos(bank_angle)
        double bank_rad = bank_angle * M_PI / 180.0;
        banked_condition.load_factor_g = 1.0 / std::cos(bank_rad);
        banked_condition.temperature_deviation_c = 0.0;
        banked_condition.condition_name = "Bank_" + std::to_string(static_cast<int>(bank_angle));

        auto result = validator_->validateAtTestPoint(
            sps_.get(), clean_config, banked_condition, test_config);

        EXPECT_TRUE(result.measurement.warning_activated)
            << "Warning should activate in " << bank_angle << " deg bank";

        double tolerance = SPSWarningThresholdAccuracyValidator::
                          STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
        EXPECT_LE(std::abs(result.measurement.threshold_error_deg), tolerance)
            << bank_angle << " deg bank: threshold error "
            << result.measurement.threshold_error_deg << " exceeds tolerance";
    }
}

/**
 * @test Validate warning threshold accuracy at altitude extremes
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 */
TEST_F(SPSWarningThresholdAccuracyTest, AltitudeExtremesThresholdAccuracy) {
    SPSWarningThresholdAccuracyValidator::FlightConfiguration clean_config;
    clean_config.flap_position_deg = 0.0;
    clean_config.gear_extended = false;
    clean_config.weight_fraction = 0.85;
    clean_config.cg_position_mac = 0.25;
    clean_config.config_name = "Clean";

    std::vector<double> altitudes = {0.0, 5000.0, 10000.0, 20000.0, 25000.0};

    auto test_config = createStandardTestConfig();

    for (double altitude : altitudes) {
        SPSWarningThresholdAccuracyValidator::FlightCondition condition;
        condition.altitude_ft = altitude;
        // Adjust Mach for altitude
        condition.mach_number = 0.25 + (altitude / 100000.0);
        condition.bank_angle_deg = 0.0;
        condition.load_factor_g = 1.0;
        condition.temperature_deviation_c = 0.0;
        condition.condition_name = "Alt_" + std::to_string(static_cast<int>(altitude));

        auto result = validator_->validateAtTestPoint(
            sps_.get(), clean_config, condition, test_config);

        EXPECT_TRUE(result.measurement.warning_activated)
            << "Warning should activate at " << altitude << " ft";

        double tolerance = SPSWarningThresholdAccuracyValidator::
                          STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
        EXPECT_LE(std::abs(result.measurement.threshold_error_deg), tolerance)
            << altitude << " ft: threshold error exceeds tolerance";
    }
}

/**
 * @test Validate warning threshold accuracy with weight variations
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 */
TEST_F(SPSWarningThresholdAccuracyTest, WeightVariationsThresholdAccuracy) {
    std::vector<double> weight_fractions = {0.55, 0.70, 0.85, 0.95, 1.0};

    SPSWarningThresholdAccuracyValidator::FlightCondition condition;
    condition.altitude_ft = 10000.0;
    condition.mach_number = 0.30;
    condition.bank_angle_deg = 0.0;
    condition.load_factor_g = 1.0;
    condition.temperature_deviation_c = 0.0;
    condition.condition_name = "Standard";

    auto test_config = createStandardTestConfig();

    for (double weight : weight_fractions) {
        SPSWarningThresholdAccuracyValidator::FlightConfiguration config;
        config.flap_position_deg = 0.0;
        config.gear_extended = false;
        config.weight_fraction = weight;
        config.cg_position_mac = 0.25;
        config.config_name = "Weight_" + std::to_string(static_cast<int>(weight * 100)) + "pct";

        auto result = validator_->validateAtTestPoint(
            sps_.get(), config, condition, test_config);

        EXPECT_TRUE(result.measurement.warning_activated)
            << "Warning should activate at " << weight * 100 << "% weight";

        double tolerance = SPSWarningThresholdAccuracyValidator::
                          STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
        EXPECT_LE(std::abs(result.measurement.threshold_error_deg), tolerance)
            << weight * 100 << "% weight: threshold error exceeds tolerance";
    }
}

/**
 * @test Validate warning threshold accuracy with CG variations
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 */
TEST_F(SPSWarningThresholdAccuracyTest, CGVariationsThresholdAccuracy) {
    std::vector<double> cg_positions = {0.15, 0.20, 0.25, 0.30, 0.35};

    SPSWarningThresholdAccuracyValidator::FlightCondition condition;
    condition.altitude_ft = 10000.0;
    condition.mach_number = 0.30;
    condition.bank_angle_deg = 0.0;
    condition.load_factor_g = 1.0;
    condition.temperature_deviation_c = 0.0;
    condition.condition_name = "Standard";

    auto test_config = createStandardTestConfig();

    for (double cg : cg_positions) {
        SPSWarningThresholdAccuracyValidator::FlightConfiguration config;
        config.flap_position_deg = 0.0;
        config.gear_extended = false;
        config.weight_fraction = 0.85;
        config.cg_position_mac = cg;
        config.config_name = "CG_" + std::to_string(static_cast<int>(cg * 100)) + "MAC";

        auto result = validator_->validateAtTestPoint(
            sps_.get(), config, condition, test_config);

        EXPECT_TRUE(result.measurement.warning_activated)
            << "Warning should activate at " << cg * 100 << "% MAC CG";

        double tolerance = SPSWarningThresholdAccuracyValidator::
                          STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
        EXPECT_LE(std::abs(result.measurement.threshold_error_deg), tolerance)
            << cg * 100 << "% MAC CG: threshold error exceeds tolerance";
    }
}

/**
 * @test Validate comprehensive test matrix
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 * @requirement [VR-SP-03] Verify measured AoA at warning onset matches design margin
 */
TEST_F(SPSWarningThresholdAccuracyTest, ComprehensiveTestMatrix) {
    auto configurations = SPSWarningThresholdAccuracyValidator::createStandardConfigurations();
    auto conditions = SPSWarningThresholdAccuracyValidator::createStandardConditions();

    auto test_config = createStandardTestConfig();
    test_config.test_name = "Comprehensive_Matrix";

    auto stats = validator_->validateCustomMatrix(
        sps_.get(), configurations, conditions, test_config);

    std::cout << "\n=== Comprehensive Test Matrix Results ===" << std::endl;
    std::cout << "Total test points: " << stats.total_test_points << std::endl;
    std::cout << "Compliant: " << stats.compliant_points << std::endl;
    std::cout << "Non-compliant: " << stats.non_compliant_points << std::endl;
    std::cout << "Compliance: " << stats.compliance_percentage << "%" << std::endl;
    std::cout << "Mean error: " << stats.mean_threshold_error_deg << " deg" << std::endl;
    std::cout << "Max error: " << stats.max_threshold_error_deg << " deg" << std::endl;
    std::cout << "Std dev: " << stats.std_dev_threshold_error_deg << " deg" << std::endl;

    // All test points must pass
    EXPECT_TRUE(stats.overall_compliant)
        << stats.non_compliant_points << " test points failed PR-SP-06";

    // Generate and output certification report
    std::string report = validator_->generateCertificationReport(stats);
    std::cout << "\n" << report << std::endl;
}

/**
 * @test Validate corner case configurations
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 */
TEST_F(SPSWarningThresholdAccuracyTest, CornerCaseConfigurations) {
    auto corner_configs = SPSWarningThresholdAccuracyValidator::createCornerCaseConfigurations();

    SPSWarningThresholdAccuracyValidator::FlightCondition condition;
    condition.altitude_ft = 10000.0;
    condition.mach_number = 0.30;
    condition.bank_angle_deg = 0.0;
    condition.load_factor_g = 1.0;
    condition.temperature_deviation_c = 0.0;
    condition.condition_name = "Standard";

    auto test_config = createStandardTestConfig();

    for (const auto& config : corner_configs) {
        auto result = validator_->validateAtTestPoint(
            sps_.get(), config, condition, test_config);

        std::cout << "Corner case: " << config.config_name
                  << " - Error: " << result.measurement.threshold_error_deg << " deg"
                  << " - " << (result.requirement_met ? "PASS" : "FAIL") << std::endl;

        EXPECT_TRUE(result.measurement.warning_activated)
            << "Warning should activate in corner case: " << config.config_name;

        double tolerance = SPSWarningThresholdAccuracyValidator::
                          STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
        EXPECT_LE(std::abs(result.measurement.threshold_error_deg), tolerance)
            << config.config_name << ": threshold error exceeds tolerance";
    }
}

/**
 * @test Validate critical flight conditions
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 */
TEST_F(SPSWarningThresholdAccuracyTest, CriticalFlightConditions) {
    auto critical_conditions = SPSWarningThresholdAccuracyValidator::createCriticalConditions();

    SPSWarningThresholdAccuracyValidator::FlightConfiguration clean_config;
    clean_config.flap_position_deg = 0.0;
    clean_config.gear_extended = false;
    clean_config.weight_fraction = 0.85;
    clean_config.cg_position_mac = 0.25;
    clean_config.config_name = "Clean";

    auto test_config = createStandardTestConfig();

    for (const auto& condition : critical_conditions) {
        auto result = validator_->validateAtTestPoint(
            sps_.get(), clean_config, condition, test_config);

        std::cout << "Critical condition: " << condition.condition_name
                  << " - Error: " << result.measurement.threshold_error_deg << " deg"
                  << " - " << (result.requirement_met ? "PASS" : "FAIL") << std::endl;

        EXPECT_TRUE(result.measurement.warning_activated)
            << "Warning should activate in critical condition: " << condition.condition_name;

        double tolerance = SPSWarningThresholdAccuracyValidator::
                          STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
        EXPECT_LE(std::abs(result.measurement.threshold_error_deg), tolerance)
            << condition.condition_name << ": threshold error exceeds tolerance";
    }
}

/**
 * @test Generate requirements traceability matrix
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
 * @requirement [VR-SP-03] Verify measured AoA at warning onset matches design margin
 */
TEST_F(SPSWarningThresholdAccuracyTest, GenerateTraceabilityMatrix) {
    auto configurations = SPSWarningThresholdAccuracyValidator::createStandardConfigurations();
    auto conditions = SPSWarningThresholdAccuracyValidator::createStandardConditions();

    auto test_config = createStandardTestConfig();
    test_config.test_name = "Traceability_Validation";

    auto stats = validator_->validateCustomMatrix(
        sps_.get(), configurations, conditions, test_config);

    std::string matrix = validator_->generateTraceabilityMatrix(stats);
    std::cout << "\n" << matrix << std::endl;

    // Verify traceability
    EXPECT_TRUE(stats.overall_compliant)
        << "PR-SP-06 verification failed";
}

/**
 * @test Validate design margin accuracy
 * @requirement [VR-SP-03] Verify measured AoA at warning onset versus actual
 *              stall AoA matches design margin
 */
TEST_F(SPSWarningThresholdAccuracyTest, DesignMarginAccuracy) {
    SPSWarningThresholdAccuracyValidator::FlightConfiguration clean_config;
    clean_config.flap_position_deg = 0.0;
    clean_config.gear_extended = false;
    clean_config.weight_fraction = 0.85;
    clean_config.cg_position_mac = 0.25;
    clean_config.config_name = "Clean";

    SPSWarningThresholdAccuracyValidator::FlightCondition standard_condition;
    standard_condition.altitude_ft = 10000.0;
    standard_condition.mach_number = 0.30;
    standard_condition.bank_angle_deg = 0.0;
    standard_condition.load_factor_g = 1.0;
    standard_condition.temperature_deviation_c = 0.0;
    standard_condition.condition_name = "Standard";

    auto test_config = createStandardTestConfig();

    auto result = validator_->validateAtTestPoint(
        sps_.get(), clean_config, standard_condition, test_config);

    // Verify design margin is maintained
    double expected_margin = config_.stall_params.warning_margin_deg;
    double margin_error = std::abs(result.measurement.actual_margin_deg -
                                   result.measurement.design_margin_deg);

    std::cout << "Design margin: " << result.measurement.design_margin_deg << " deg" << std::endl;
    std::cout << "Actual margin: " << result.measurement.actual_margin_deg << " deg" << std::endl;
    std::cout << "Margin error: " << margin_error << " deg" << std::endl;

    // Margin accuracy should also be within tolerance
    double tolerance = SPSWarningThresholdAccuracyValidator::
                      STALL_WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEGREES;
    EXPECT_LE(margin_error, tolerance)
        << "Design margin deviation exceeds tolerance per VR-SP-03";
}

} // namespace test
} // namespace ap
