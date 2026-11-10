/**
 * @file sps_warning_duration_validation_test.cpp
 * @brief Comprehensive test for SPS 3-second warning duration validation
 *
 * Tests explicit validation of sustained 3-second warning under nominal conditions
 * per Section 5.2:
 * "The system shall maintain at least a 3-second warning prior to entering
 * a fully stalled condition, under nominal flight conditions."
 *
 * DO-178C Verification Requirements:
 * - [VR-SP-01]: Simulator and flight tests shall induce near-stall flight conditions
 *              and verify timely warnings and stick pusher behavior
 * - [VR-SP-03]: Tests shall verify measured angle-of-attack at warning onset versus
 *              actual stall angle-of-attack matches design margin
 *
 * Performance Requirements Verified:
 * - [PR-SP-01]: Pre-stall warning at least 5 knots or equivalent AoA margin above stall
 * - [PR-SP-02]: At least 3 seconds warning prior to entering fully stalled condition
 * - [PR-SP-06]: Stall warning threshold accuracy of +/- 1 degree AoA
 *
 * Internal Requirements traced:
 * - STALL-2.2: 3-second warning duration validation
 * - STALL-5.1: DAL A stall protection with proper warning timing
 *
 * DAL: A (catastrophic failure condition)
 */

#include <gtest/gtest.h>
#include "sps_warning_duration_validator.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "certification_test_framework.h"
#include <memory>
#include <iostream>

namespace ap {
namespace test {

class SPSWarningDurationValidationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize aircraft configuration
        config_.name = "Test Aircraft";
        config_.mass_kg = 2500.0;
        config_.wing_area_m2 = 16.0;
        config_.max_altitude = 40000.0;

        // Create SPS
        sps_ = std::make_unique<StandardSPS>(config_);
        ASSERT_EQ(sps_->initialize(), StatusCode::OK);
        sps_->setEnabled(true);

        // Set stall characteristics
        auto* std_sps = dynamic_cast<StandardSPS*>(sps_.get());
        if (std_sps) {
            std_sps->setStallAoA(15.0);          // Stall at 15 degrees AoA
            std_sps->setWarningMargin(5.0);      // Warning at 10 degrees AoA
            std_sps->setProtectionMargin(2.0);   // Protection at 13 degrees AoA
        }

        // Create validator
        validator_ = std::make_unique<SPSWarningDurationValidator>(config_);
        validator_->setVerboseLogging(true);
    }

    AircraftConfiguration config_;
    std::unique_ptr<StallProtectionSystem> sps_;
    std::unique_ptr<SPSWarningDurationValidator> validator_;
};

/**
 * @test Single scenario validation
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [PR-SP-02] At least 3 seconds warning prior to fully stalled condition
 */
TEST_F(SPSWarningDurationValidationTest, SingleScenarioValidation) {
    std::cout << "\n=== Test: Single Scenario Validation ===" << std::endl;

    // Create a nominal scenario
    SPSWarningDurationValidator::ApproachScenario scenario;
    scenario.scenario_name = "Nominal Approach Test";
    scenario.initial_airspeed_kts = 150.0;
    scenario.deceleration_rate_kts_sec = 2.0;
    scenario.initial_aoa_deg = 4.0;
    scenario.aoa_rate_deg_sec = 1.0;
    scenario.conditions.altitude_ft = 10000.0;
    scenario.conditions.temperature_c = 15.0;
    scenario.conditions.turbulence_level = 0.0;
    scenario.conditions.ice_contamination = 0.0;

    // Verify conditions are nominal
    ASSERT_TRUE(scenario.conditions.isNominal())
        << "Test scenario must have nominal conditions";

    // Validate scenario
    auto result = validator_->validateScenario(sps_.get(), scenario);

    // Verify warning was activated
    EXPECT_TRUE(result.warning_activated)
        << "Warning should activate during approach to stall";

    // Verify warning duration meets requirement
    EXPECT_TRUE(result.meets_requirement)
        << "Warning duration must meet 3-second requirement. Actual: "
        << result.warning_duration_sec << " seconds";

    EXPECT_GE(result.warning_duration_sec, 3.0)
        << "Warning duration must be at least 3 seconds";

    // Verify positive margin
    EXPECT_GT(result.margin_sec, 0.0)
        << "Should have positive margin above minimum requirement";

    // Log detailed results
    std::cout << validator_->generateTestLog(result) << std::endl;
}

/**
 * @test Standard nominal scenarios validation
 * Validates multiple standard nominal scenarios
 */
TEST_F(SPSWarningDurationValidationTest, StandardNominalScenarios) {
    std::cout << "\n=== Test: Standard Nominal Scenarios ===" << std::endl;

    // Run validation on all standard scenarios
    auto stats = validator_->validateMultipleScenarios(sps_.get());

    // All scenarios should pass
    EXPECT_GT(stats.total_scenarios, 0)
        << "Should have tested multiple scenarios";

    EXPECT_EQ(stats.passed_scenarios, stats.total_scenarios)
        << "All nominal scenarios should meet the 3-second requirement";

    EXPECT_EQ(stats.failed_scenarios, 0)
        << "No scenarios should fail under nominal conditions";

    // Verify statistics
    EXPECT_GE(stats.average_duration_sec, 3.0)
        << "Average duration should meet requirement";

    EXPECT_GE(stats.min_duration_sec, 3.0)
        << "Minimum duration should meet requirement";

    EXPECT_GT(stats.average_margin_sec, 0.0)
        << "Should have positive average margin";

    // Generate and display certification report
    std::string report = validator_->generateCertificationReport(stats);
    std::cout << report << std::endl;
}

/**
 * @test Altitude sweep validation
 * Validates warning duration across different altitudes
 */
TEST_F(SPSWarningDurationValidationTest, AltitudeSweepValidation) {
    std::cout << "\n=== Test: Altitude Sweep Validation ===" << std::endl;

    // Test at multiple altitudes
    std::vector<double> altitudes = {
        2000.0,   // Low altitude
        5000.0,
        10000.0,  // Mid altitude
        20000.0,
        35000.0   // High altitude
    };

    auto scenarios = SPSWarningDurationValidator::createAltitudeSweepScenarios(altitudes);
    auto stats = validator_->validateCustomScenarios(sps_.get(), scenarios);

    // All altitude scenarios should pass
    EXPECT_EQ(stats.passed_scenarios, stats.total_scenarios)
        << "3-second warning should be maintained at all altitudes";

    // Verify each altitude passed
    for (const auto& result : stats.all_results) {
        EXPECT_TRUE(result.meets_requirement)
            << "Scenario " << result.scenario_name << " failed";
        EXPECT_GE(result.warning_duration_sec, 3.0)
            << "Altitude " << result.conditions.altitude_ft << " ft had insufficient warning time";
    }

    std::cout << validator_->generateCertificationReport(stats) << std::endl;
}

/**
 * @test Configuration sweep validation
 * Validates warning duration across different aircraft configurations
 */
TEST_F(SPSWarningDurationValidationTest, ConfigurationSweepValidation) {
    std::cout << "\n=== Test: Configuration Sweep Validation ===" << std::endl;

    auto scenarios = SPSWarningDurationValidator::createConfigurationSweepScenarios();
    auto stats = validator_->validateCustomScenarios(sps_.get(), scenarios);

    // All configuration scenarios should pass
    EXPECT_EQ(stats.passed_scenarios, stats.total_scenarios)
        << "3-second warning should be maintained in all configurations";

    std::cout << validator_->generateCertificationReport(stats) << std::endl;
}

/**
 * @test Slow deceleration scenario
 * Validates warning duration with slow approach to stall
 */
TEST_F(SPSWarningDurationValidationTest, SlowDecelerationScenario) {
    std::cout << "\n=== Test: Slow Deceleration Scenario ===" << std::endl;

    SPSWarningDurationValidator::ApproachScenario scenario;
    scenario.scenario_name = "Very Slow Approach";
    scenario.initial_airspeed_kts = 160.0;
    scenario.deceleration_rate_kts_sec = 1.0;  // Very slow deceleration
    scenario.initial_aoa_deg = 3.0;
    scenario.aoa_rate_deg_sec = 0.5;  // Very gradual AoA increase
    scenario.conditions.altitude_ft = 10000.0;

    ASSERT_TRUE(scenario.conditions.isNominal());

    auto result = validator_->validateScenario(sps_.get(), scenario);

    EXPECT_TRUE(result.meets_requirement)
        << "Slow approach should provide ample warning time";

    // Slow approaches should have generous warning duration
    EXPECT_GE(result.warning_duration_sec, 4.0)
        << "Slow approach should have at least 4 seconds warning";

    std::cout << validator_->generateTestLog(result) << std::endl;
}

/**
 * @test Fast deceleration scenario
 * Validates warning duration with fast approach to stall
 */
TEST_F(SPSWarningDurationValidationTest, FastDecelerationScenario) {
    std::cout << "\n=== Test: Fast Deceleration Scenario ===" << std::endl;

    SPSWarningDurationValidator::ApproachScenario scenario;
    scenario.scenario_name = "Fast Approach";
    scenario.initial_airspeed_kts = 180.0;
    scenario.deceleration_rate_kts_sec = 4.0;  // Fast deceleration
    scenario.initial_aoa_deg = 2.0;
    scenario.aoa_rate_deg_sec = 2.0;  // Rapid AoA increase
    scenario.conditions.altitude_ft = 10000.0;

    ASSERT_TRUE(scenario.conditions.isNominal());

    auto result = validator_->validateScenario(sps_.get(), scenario);

    // Even fast approaches must meet minimum 3-second requirement
    EXPECT_TRUE(result.meets_requirement)
        << "Fast approach must still meet 3-second requirement";

    EXPECT_GE(result.warning_duration_sec, 3.0)
        << "Minimum 3 seconds required even for fast approaches";

    std::cout << validator_->generateTestLog(result) << std::endl;
}

TEST_F(SPSWarningDurationValidationTest, NominalAoARateIncludesAnnunciationTime) {
    AircraftConfiguration bounded_config = config_;
    bounded_config.stall_params.warning_margin_deg = 3.0;
    bounded_config.stall_params.nominal_max_aoa_rate_deg_per_sec = 2.0;
    bounded_config.stall_params.warning_annunciation_latency_sec = 0.5;

    auto bounded_sps = std::make_unique<StandardSPS>(bounded_config);
    ASSERT_EQ(bounded_sps->initialize(), StatusCode::OK);
    bounded_sps->setStallAoA(15.0);
    bounded_sps->setWarningMargin(3.0);

    SPSWarningDurationValidator bounded_validator(bounded_config);
    bounded_validator.setTimeStep(0.02);

    SPSWarningDurationValidator::ApproachScenario scenario;
    scenario.scenario_name = "Nominal AoA rate with display delay";
    scenario.initial_airspeed_kts = 160.0;
    scenario.deceleration_rate_kts_sec = 1.0;
    scenario.initial_aoa_deg = 2.0;
    scenario.aoa_rate_deg_sec = 2.0;
    scenario.conditions.altitude_ft = 10000.0;

    const auto result = bounded_validator.validateScenario(bounded_sps.get(), scenario);

    EXPECT_TRUE(result.meets_requirement)
        << "Warning lead time must remain above the minimum for the configured nominal AoA rate";
    EXPECT_GE(result.warning_duration_sec,
              3.0 + bounded_config.stall_params.warning_annunciation_latency_sec)
        << "Measured warning lead time must include the configured display delay";
}

/**
 * @test Warning margin validation
 * @requirement [VR-SP-03] Tests shall verify measured AoA at warning onset versus
 *              actual stall AoA matches design margin
 * @requirement [PR-SP-01] Pre-stall warning at least 5 knots or equivalent AoA margin above stall
 */
TEST_F(SPSWarningDurationValidationTest, WarningMarginValidation) {
    std::cout << "\n=== Test: Warning Margin Validation ===" << std::endl;

    SPSWarningDurationValidator::ApproachScenario scenario;
    scenario.scenario_name = "Margin Validation";
    scenario.initial_airspeed_kts = 150.0;
    scenario.deceleration_rate_kts_sec = 2.0;
    scenario.initial_aoa_deg = 4.0;
    scenario.aoa_rate_deg_sec = 1.0;
    scenario.conditions.altitude_ft = 10000.0;

    auto result = validator_->validateScenario(sps_.get(), scenario);

    ASSERT_TRUE(result.warning_activated);

    // Verify warning activates well before stall
    double aoa_margin = result.stall_aoa_deg - result.warning_aoa_deg;
    EXPECT_GE(aoa_margin, 3.0)
        << "Warning should activate at least 3 degrees before stall AoA";

    double speed_margin = result.warning_airspeed_kts - result.stall_airspeed_kts;
    EXPECT_GE(speed_margin, 5.0)
        << "Warning should activate at least 5 knots before stall speed";

    std::cout << "AoA Margin: " << aoa_margin << " degrees" << std::endl;
    std::cout << "Speed Margin: " << speed_margin << " knots" << std::endl;
}

/**
 * @test Non-nominal conditions rejection
 * Validates that validator rejects non-nominal conditions
 */
TEST_F(SPSWarningDurationValidationTest, NonNominalConditionsRejection) {
    std::cout << "\n=== Test: Non-Nominal Conditions Rejection ===" << std::endl;

    // Create scenario with turbulence (non-nominal)
    SPSWarningDurationValidator::ApproachScenario scenario;
    scenario.scenario_name = "Turbulent Conditions";
    scenario.initial_airspeed_kts = 150.0;
    scenario.deceleration_rate_kts_sec = 2.0;
    scenario.initial_aoa_deg = 4.0;
    scenario.aoa_rate_deg_sec = 1.0;
    scenario.conditions.altitude_ft = 10000.0;
    scenario.conditions.turbulence_level = 0.5;  // Moderate turbulence - NOT nominal

    // Verify conditions are NOT nominal
    EXPECT_FALSE(scenario.conditions.isNominal())
        << "Turbulent conditions should not be nominal";

    auto result = validator_->validateScenario(sps_.get(), scenario);

    // Should reject non-nominal conditions
    EXPECT_FALSE(result.meets_requirement)
        << "Validator should not validate non-nominal conditions";

    EXPECT_FALSE(result.failure_reason.empty())
        << "Should provide failure reason for non-nominal conditions";

    std::cout << "Rejection reason: " << result.failure_reason << std::endl;
}

/**
 * @test Certification report generation
 * Validates that certification reports are properly generated
 */
TEST_F(SPSWarningDurationValidationTest, CertificationReportGeneration) {
    std::cout << "\n=== Test: Certification Report Generation ===" << std::endl;

    auto stats = validator_->validateMultipleScenarios(sps_.get());
    std::string report = validator_->generateCertificationReport(stats);

    // Verify report contains key elements
    EXPECT_TRUE(report.find("DO-178C DAL A") != std::string::npos)
        << "Report should reference DO-178C DAL A";

    EXPECT_TRUE(report.find("3-second") != std::string::npos)
        << "Report should mention 3-second requirement";

    EXPECT_TRUE(report.find("PASS") != std::string::npos ||
                report.find("FAIL") != std::string::npos)
        << "Report should have clear pass/fail status";

    EXPECT_TRUE(report.find("Total Scenarios") != std::string::npos)
        << "Report should include scenario count";

    // Report should be substantial
    EXPECT_GT(report.length(), 500)
        << "Certification report should be detailed";

    std::cout << "Report length: " << report.length() << " characters" << std::endl;
}

/**
 * @test Custom time step validation
 * Validates validator works with different time steps
 */
TEST_F(SPSWarningDurationValidationTest, CustomTimeStep) {
    std::cout << "\n=== Test: Custom Time Step ===" << std::endl;

    // Test with finer time resolution
    validator_->setTimeStep(0.05);  // 50ms steps

    SPSWarningDurationValidator::ApproachScenario scenario;
    scenario.scenario_name = "Fine Time Step";
    scenario.initial_airspeed_kts = 150.0;
    scenario.deceleration_rate_kts_sec = 2.0;
    scenario.initial_aoa_deg = 4.0;
    scenario.aoa_rate_deg_sec = 1.0;
    scenario.conditions.altitude_ft = 10000.0;

    auto result = validator_->validateScenario(sps_.get(), scenario);

    EXPECT_TRUE(result.meets_requirement)
        << "Should work with finer time resolution";

    std::cout << "Warning duration with 50ms steps: "
              << result.warning_duration_sec << " seconds" << std::endl;
}

/**
 * @test Repeatability validation
 * Validates that validation results are repeatable
 */
TEST_F(SPSWarningDurationValidationTest, RepeatabilityValidation) {
    std::cout << "\n=== Test: Repeatability Validation ===" << std::endl;

    SPSWarningDurationValidator::ApproachScenario scenario;
    scenario.scenario_name = "Repeatability Test";
    scenario.initial_airspeed_kts = 150.0;
    scenario.deceleration_rate_kts_sec = 2.0;
    scenario.initial_aoa_deg = 4.0;
    scenario.aoa_rate_deg_sec = 1.0;
    scenario.conditions.altitude_ft = 10000.0;

    // Run same scenario multiple times
    auto result1 = validator_->validateScenario(sps_.get(), scenario);
    auto result2 = validator_->validateScenario(sps_.get(), scenario);
    auto result3 = validator_->validateScenario(sps_.get(), scenario);

    // Results should be consistent
    EXPECT_TRUE(result1.meets_requirement);
    EXPECT_TRUE(result2.meets_requirement);
    EXPECT_TRUE(result3.meets_requirement);

    // Durations should be very similar (within 10%)
    double avg_duration = (result1.warning_duration_sec +
                          result2.warning_duration_sec +
                          result3.warning_duration_sec) / 3.0;

    EXPECT_NEAR(result1.warning_duration_sec, avg_duration, avg_duration * 0.1);
    EXPECT_NEAR(result2.warning_duration_sec, avg_duration, avg_duration * 0.1);
    EXPECT_NEAR(result3.warning_duration_sec, avg_duration, avg_duration * 0.1);

    std::cout << "Run 1: " << result1.warning_duration_sec << " seconds" << std::endl;
    std::cout << "Run 2: " << result2.warning_duration_sec << " seconds" << std::endl;
    std::cout << "Run 3: " << result3.warning_duration_sec << " seconds" << std::endl;
    std::cout << "Average: " << avg_duration << " seconds" << std::endl;
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
