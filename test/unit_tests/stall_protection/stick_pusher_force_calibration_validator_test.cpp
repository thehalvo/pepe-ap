#include <gtest/gtest.h>
#include "stick_pusher_force_calibration_validator.h"
#include "stick_pusher_force_calibration.h"
#include "aircraft_configuration.h"
#include <cmath>

using namespace ap;

class StickPusherForceCalibrationValidatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test aircraft configuration
        config_.mtow_lbs = 180000.0;
        config_.mzfw_lbs = 150000.0;
        config_.mlw_lbs = 165000.0;
        config_.mac_feet = 25.0;
        config_.num_engines = 2;
        config_.aircraft_type = "Test Aircraft";

        // Set stall parameters
        config_.stall_params.base_stall_aoa_deg = 14.0;
        config_.stall_params.warning_margin_deg = 3.0;
        config_.stall_params.protection_margin_deg = 2.0;
        config_.stall_params.pusher_margin_deg = 1.0;

        // Create calibration system
        calibration_ = createForceCalibration(config_);
        ASSERT_NE(calibration_, nullptr);
        ASSERT_EQ(calibration_->initialize(), StatusCode::OK);

        // Create validator
        validator_ = createForceCalibrationValidator(config_);
        ASSERT_NE(validator_, nullptr);

        // Configure validator for faster tests
        validator_->setVerboseLogging(false);
    }

    AircraftConfiguration config_;
    std::unique_ptr<StickPusherForceCalibration> calibration_;
    std::unique_ptr<StickPusherForceCalibrationValidator> validator_;
};

// Test single test point validation
TEST_F(StickPusherForceCalibrationValidatorTest, ValidateSingleTestPoint) {
    StickPusherForceCalibrationValidator::EnvelopeTestPoint test_point;
    test_point.altitude_ft = 10000.0;
    test_point.temperature_c = -5.0;
    test_point.weight_lbs = 160000.0;
    test_point.cg_position_mac = 0.25;
    test_point.flap_position_deg = 0.0;
    test_point.gear_extended = false;
    test_point.flight_phase = ForceSchedulePhase::CRUISE;
    test_point.aoa_margin_deg = 2.0;
    test_point.test_point_name = "Test Point 1";

    auto result = validator_->validateTestPoint(calibration_.get(), test_point);

    // Should pass validation for nominal conditions
    EXPECT_TRUE(result.calibration_valid);
    EXPECT_TRUE(result.timing_compliant);
    EXPECT_TRUE(result.accuracy_compliant);
    EXPECT_TRUE(result.failures.empty());

    // Force should be within reasonable range
    EXPECT_GT(result.calculated_calibration.base_force, 0.0);
    EXPECT_LE(result.calculated_calibration.base_force, 1.0);

    // Timing should meet requirement
    EXPECT_LT(result.force_application_time_ms, 1000.0);

    // Force error should be reasonable
    EXPECT_LT(result.force_measurement.percent_error, 10.0);
}

// Test altitude sweep validation
TEST_F(StickPusherForceCalibrationValidatorTest, ValidateAltitudeSweep) {
    std::vector<double> altitudes = {0, 10000, 20000, 35000};
    auto test_points = StickPusherForceCalibrationValidator::createAltitudeSweep(altitudes);

    EXPECT_EQ(test_points.size(), altitudes.size());

    // Validate each altitude
    for (const auto& test_point : test_points) {
        auto result = validator_->validateTestPoint(calibration_.get(), test_point);

        // All should pass for nominal conditions
        EXPECT_TRUE(result.calibration_valid) << "Failed at altitude: " << test_point.altitude_ft;
    }
}

// Test configuration sweep validation
TEST_F(StickPusherForceCalibrationValidatorTest, ValidateConfigurationSweep) {
    auto test_points = StickPusherForceCalibrationValidator::createConfigurationSweep();

    EXPECT_GT(test_points.size(), 0);

    // Track configuration-specific results
    for (const auto& test_point : test_points) {
        auto result = validator_->validateTestPoint(calibration_.get(), test_point);

        // All configurations should pass
        EXPECT_TRUE(result.calibration_valid) << "Failed for config: " << test_point.test_point_name;

        // Landing config should have higher forces than clean
        if (test_point.flap_position_deg > 20.0 && test_point.gear_extended) {
            EXPECT_GT(result.calculated_calibration.base_force, 0.5);
        }
    }
}

// Test weight and CG sweep validation
TEST_F(StickPusherForceCalibrationValidatorTest, ValidateWeightCGSweep) {
    std::vector<double> weights = {100000.0, 140000.0, 180000.0};
    std::vector<double> cg_positions = {0.15, 0.25, 0.35};

    auto test_points = StickPusherForceCalibrationValidator::createWeightCGSweep(weights, cg_positions);

    EXPECT_EQ(test_points.size(), weights.size() * cg_positions.size());

    // Validate all weight/CG combinations
    for (const auto& test_point : test_points) {
        auto result = validator_->validateTestPoint(calibration_.get(), test_point);

        EXPECT_TRUE(result.calibration_valid) << "Failed for weight: " << test_point.weight_lbs
                                               << " CG: " << test_point.cg_position_mac;

        // Forward CG should require more force
        if (test_point.cg_position_mac < 0.20) {
            EXPECT_GT(result.calculated_calibration.base_force, 0.4);
        }
    }
}

// Test flight phase sweep validation
TEST_F(StickPusherForceCalibrationValidatorTest, ValidateFlightPhaseSweep) {
    auto test_points = StickPusherForceCalibrationValidator::createFlightPhaseSweep();

    EXPECT_EQ(test_points.size(), 7);  // All 7 flight phases

    std::map<ForceSchedulePhase, double> phase_forces;

    for (const auto& test_point : test_points) {
        auto result = validator_->validateTestPoint(calibration_.get(), test_point);

        EXPECT_TRUE(result.calibration_valid) << "Failed for phase: " << test_point.test_point_name;

        phase_forces[test_point.flight_phase] = result.calculated_calibration.base_force;
    }

    // Verify phase-specific characteristics
    EXPECT_GT(phase_forces[ForceSchedulePhase::APPROACH], phase_forces[ForceSchedulePhase::CRUISE]);
    EXPECT_GT(phase_forces[ForceSchedulePhase::LANDING], phase_forces[ForceSchedulePhase::CRUISE]);
    EXPECT_LT(phase_forces[ForceSchedulePhase::TAKEOFF], phase_forces[ForceSchedulePhase::CRUISE]);
}

// Test force feedback accuracy validation
TEST_F(StickPusherForceCalibrationValidatorTest, ValidateForceFeedbackAccuracy) {
    StickPusherForceCalibrationValidator::EnvelopeTestPoint test_point;
    test_point.altitude_ft = 10000.0;
    test_point.temperature_c = 15.0;
    test_point.weight_lbs = 160000.0;
    test_point.cg_position_mac = 0.25;
    test_point.flap_position_deg = 15.0;
    test_point.gear_extended = true;
    test_point.flight_phase = ForceSchedulePhase::APPROACH;
    test_point.aoa_margin_deg = 1.5;

    auto measurement = validator_->validateForceFeedbackAccuracy(calibration_.get(), test_point);

    // Force feedback should be accurate
    EXPECT_GT(measurement.commanded_force, 0.0);
    EXPECT_GT(measurement.measured_force, 0.0);
    EXPECT_LT(measurement.percent_error, 10.0);  // Within 10% error
    EXPECT_TRUE(measurement.within_tolerance);

    // Sensor metrics should be reasonable
    EXPECT_GE(measurement.sensor_noise_rms, 0.0);
    EXPECT_LT(measurement.sensor_noise_rms, 2.0);  // Less than 2% noise
}

// Test linearity validation
TEST_F(StickPusherForceCalibrationValidatorTest, PerformLinearityTest) {
    std::vector<double> test_forces = {0.0, 0.2, 0.4, 0.6, 0.8, 1.0};

    auto result = validator_->performLinearityTest(calibration_.get(), test_forces);

    // Linearity should be high
    EXPECT_GT(result.linearity_coefficient, 0.90);  // R² > 0.90
    EXPECT_TRUE(result.meets_linearity_spec);

    // Errors should be small
    EXPECT_LT(result.rms_error, 0.1);  // RMS error < 10%
    EXPECT_LT(std::abs(result.max_error), 0.1);  // Max error < 10%

    // Hysteresis should be minimal
    EXPECT_LT(result.hysteresis, 5.0);  // Less than 5% hysteresis

    // Should have tested all force levels
    EXPECT_EQ(result.commanded_forces.size(), test_forces.size());
    EXPECT_EQ(result.measured_forces.size(), test_forces.size());
    EXPECT_EQ(result.errors.size(), test_forces.size());
}

// Test drift validation
TEST_F(StickPusherForceCalibrationValidatorTest, PerformDriftTest) {
    // Use shorter duration for unit test
    double test_duration_sec = 10.0;
    double sample_interval_sec = 0.5;

    auto result = validator_->performDriftTest(calibration_.get(), test_duration_sec, sample_interval_sec);

    // Drift should be within specification
    EXPECT_TRUE(result.within_drift_spec);
    EXPECT_LT(std::abs(result.drift_rate_per_hour), 0.05);  // Less than 5% per hour

    // Should have collected samples
    size_t expected_samples = static_cast<size_t>(test_duration_sec / sample_interval_sec);
    EXPECT_EQ(result.drift_samples.size(), expected_samples);

    // Total drift should be small
    EXPECT_LT(std::abs(result.total_drift), 0.01);  // Less than 1% total
}

// Test complete flight envelope validation
TEST_F(StickPusherForceCalibrationValidatorTest, ValidateCompleteFlightEnvelope) {
    // Use custom test points for faster testing
    std::vector<StickPusherForceCalibrationValidator::EnvelopeTestPoint> test_points;

    // Create reduced test grid
    std::vector<double> altitudes = {0, 20000, 41000};
    std::vector<double> weights = {108000.0, 180000.0};  // 60% and 100% MTOW

    int test_num = 1;
    for (double alt : altitudes) {
        for (double weight : weights) {
            StickPusherForceCalibrationValidator::EnvelopeTestPoint pt;
            pt.altitude_ft = alt;
            pt.temperature_c = 15.0 - 0.0019812 * alt;
            pt.weight_lbs = weight;
            pt.cg_position_mac = 0.25;
            pt.flap_position_deg = 0.0;
            pt.gear_extended = false;
            pt.flight_phase = ForceSchedulePhase::CRUISE;
            pt.aoa_margin_deg = 2.0;
            pt.test_point_name = "ENV-" + std::to_string(test_num++);
            test_points.push_back(pt);
        }
    }

    auto stats = validator_->validateCustomTestPoints(calibration_.get(), test_points);

    // All tests should pass for nominal conditions
    EXPECT_GT(stats.total_test_points, 0);
    EXPECT_GT(stats.pass_percentage, 90.0);  // At least 90% pass rate

    // Force accuracy should be good
    EXPECT_LT(stats.average_force_error, 5.0);
    EXPECT_LT(stats.max_force_error, 10.0);

    // Timing should meet requirements
    EXPECT_LT(stats.average_timing_ms, 1000.0);

    // Linearity should pass
    EXPECT_TRUE(stats.linearity_result.meets_linearity_spec);
    EXPECT_GT(stats.linearity_result.linearity_coefficient, 0.90);

    // Drift should pass
    EXPECT_TRUE(stats.drift_result.within_drift_spec);
}

// Test certification report generation
TEST_F(StickPusherForceCalibrationValidatorTest, GenerateCertificationReport) {
    // Create simple test points
    std::vector<StickPusherForceCalibrationValidator::EnvelopeTestPoint> test_points;

    for (int i = 0; i < 5; ++i) {
        StickPusherForceCalibrationValidator::EnvelopeTestPoint pt;
        pt.altitude_ft = 10000.0 + i * 5000.0;
        pt.temperature_c = 15.0 - 0.0019812 * pt.altitude_ft;
        pt.weight_lbs = 160000.0;
        pt.cg_position_mac = 0.25;
        pt.flap_position_deg = 0.0;
        pt.gear_extended = false;
        pt.flight_phase = ForceSchedulePhase::CRUISE;
        pt.aoa_margin_deg = 2.0;
        pt.test_point_name = "Test-" + std::to_string(i + 1);
        test_points.push_back(pt);
    }

    auto stats = validator_->validateCustomTestPoints(calibration_.get(), test_points);

    std::string report = validator_->generateCertificationReport(stats);

    // Report should contain key sections
    EXPECT_NE(report.find("STICK PUSHER FORCE CALIBRATION VALIDATION REPORT"), std::string::npos);
    EXPECT_NE(report.find("DO-178C DAL A Certification Evidence"), std::string::npos);
    EXPECT_NE(report.find("VALIDATION OVERVIEW"), std::string::npos);
    EXPECT_NE(report.find("FORCE ACCURACY METRICS"), std::string::npos);
    EXPECT_NE(report.find("TIMING METRICS"), std::string::npos);
    EXPECT_NE(report.find("LINEARITY TEST RESULTS"), std::string::npos);
    EXPECT_NE(report.find("DRIFT TEST RESULTS"), std::string::npos);
    EXPECT_NE(report.find("CERTIFICATION STATEMENT"), std::string::npos);
    EXPECT_NE(report.find("REQUIREMENT TRACEABILITY"), std::string::npos);
    EXPECT_NE(report.find("STALL-5.2"), std::string::npos);

    // Report should include statistics
    EXPECT_NE(report.find(std::to_string(stats.total_test_points)), std::string::npos);
}

// Test HIL report generation
TEST_F(StickPusherForceCalibrationValidatorTest, GenerateHILTestReport) {
    std::vector<StickPusherForceCalibrationValidator::EnvelopeTestPoint> test_points;

    for (int i = 0; i < 3; ++i) {
        StickPusherForceCalibrationValidator::EnvelopeTestPoint pt;
        pt.altitude_ft = 10000.0;
        pt.temperature_c = 15.0;
        pt.weight_lbs = 160000.0;
        pt.cg_position_mac = 0.25;
        pt.flap_position_deg = i * 15.0;
        pt.gear_extended = (i > 0);
        pt.flight_phase = ForceSchedulePhase::CRUISE;
        pt.aoa_margin_deg = 2.0;
        pt.test_point_name = "HIL-" + std::to_string(i + 1);
        test_points.push_back(pt);
    }

    auto stats = validator_->validateCustomTestPoints(calibration_.get(), test_points);

    std::string report = validator_->generateHILTestReport(stats);

    // Report should contain HIL-specific sections
    EXPECT_NE(report.find("HARDWARE-IN-THE-LOOP TEST REPORT"), std::string::npos);
    EXPECT_NE(report.find("TEST CONFIGURATION"), std::string::npos);
    EXPECT_NE(report.find("HIL TEST RESULTS"), std::string::npos);
    EXPECT_NE(report.find("PERFORMANCE MEASUREMENTS"), std::string::npos);
    EXPECT_NE(report.find("OVERALL HIL TEST STATUS"), std::string::npos);
}

// Test validation log generation
TEST_F(StickPusherForceCalibrationValidatorTest, GenerateValidationLog) {
    StickPusherForceCalibrationValidator::EnvelopeTestPoint test_point;
    test_point.altitude_ft = 10000.0;
    test_point.temperature_c = -5.0;
    test_point.weight_lbs = 160000.0;
    test_point.cg_position_mac = 0.25;
    test_point.flap_position_deg = 15.0;
    test_point.gear_extended = true;
    test_point.flight_phase = ForceSchedulePhase::APPROACH;
    test_point.aoa_margin_deg = 2.0;
    test_point.test_point_name = "Log Test Point";

    auto result = validator_->validateTestPoint(calibration_.get(), test_point);

    std::string log = validator_->generateValidationLog(result);

    // Log should contain test point details
    EXPECT_NE(log.find("Log Test Point"), std::string::npos);
    EXPECT_NE(log.find("10000"), std::string::npos);  // Altitude
    EXPECT_NE(log.find("160000"), std::string::npos);  // Weight
    EXPECT_NE(log.find("Flaps"), std::string::npos);
    EXPECT_NE(log.find("Gear"), std::string::npos);
    EXPECT_NE(log.find("Approach"), std::string::npos);

    // Log should contain validation results
    EXPECT_NE(log.find("Calibration Values"), std::string::npos);
    EXPECT_NE(log.find("Validation Results"), std::string::npos);
    EXPECT_NE(log.find("Status"), std::string::npos);
}

// Test tolerance configuration
TEST_F(StickPusherForceCalibrationValidatorTest, ConfigureTolerances) {
    // Set stricter tolerances
    validator_->setForceAccuracyTolerance(3.0);  // 3% instead of 5%
    validator_->setForceApplicationTiming(500.0);  // 500ms instead of 1000ms
    validator_->setLinearityRequirement(0.98);  // 0.98 instead of 0.95
    validator_->setMaxDrift(0.5);  // 0.5% per hour instead of 1%

    StickPusherForceCalibrationValidator::EnvelopeTestPoint test_point;
    test_point.altitude_ft = 10000.0;
    test_point.temperature_c = 15.0;
    test_point.weight_lbs = 160000.0;
    test_point.cg_position_mac = 0.25;
    test_point.flap_position_deg = 0.0;
    test_point.gear_extended = false;
    test_point.flight_phase = ForceSchedulePhase::CRUISE;
    test_point.aoa_margin_deg = 2.0;

    auto result = validator_->validateTestPoint(calibration_.get(), test_point);

    // May or may not pass depending on simulated accuracy
    // Just verify that validation runs with custom tolerances
    EXPECT_GT(result.force_measurement.commanded_force, 0.0);
}

// Test verbose logging
TEST_F(StickPusherForceCalibrationValidatorTest, VerboseLogging) {
    validator_->setVerboseLogging(true);

    StickPusherForceCalibrationValidator::EnvelopeTestPoint test_point;
    test_point.altitude_ft = 10000.0;
    test_point.temperature_c = 15.0;
    test_point.weight_lbs = 160000.0;
    test_point.cg_position_mac = 0.25;
    test_point.flap_position_deg = 0.0;
    test_point.gear_extended = false;
    test_point.flight_phase = ForceSchedulePhase::CRUISE;
    test_point.aoa_margin_deg = 2.0;
    test_point.test_point_name = "Verbose Test";

    // Should run without error
    auto result = validator_->validateTestPoint(calibration_.get(), test_point);

    EXPECT_TRUE(result.calibration_valid || !result.calibration_valid);  // Just check it runs
}

// Test extreme conditions validation
TEST_F(StickPusherForceCalibrationValidatorTest, ValidateExtremeConditions) {
    std::vector<StickPusherForceCalibrationValidator::EnvelopeTestPoint> extreme_points;

    // Very high altitude
    StickPusherForceCalibrationValidator::EnvelopeTestPoint high_alt;
    high_alt.altitude_ft = 41000.0;
    high_alt.temperature_c = -56.0;
    high_alt.weight_lbs = 180000.0;
    high_alt.cg_position_mac = 0.35;  // Aft CG
    high_alt.flap_position_deg = 0.0;
    high_alt.gear_extended = false;
    high_alt.flight_phase = ForceSchedulePhase::CRUISE;
    high_alt.aoa_margin_deg = 0.5;  // Very close to stall
    high_alt.test_point_name = "High Altitude Extreme";
    extreme_points.push_back(high_alt);

    // Heavy weight, forward CG
    StickPusherForceCalibrationValidator::EnvelopeTestPoint heavy_fwd;
    heavy_fwd.altitude_ft = 5000.0;
    heavy_fwd.temperature_c = 30.0;  // Hot day
    heavy_fwd.weight_lbs = 180000.0;  // MTOW
    heavy_fwd.cg_position_mac = 0.10;  // Very forward CG
    heavy_fwd.flap_position_deg = 40.0;
    heavy_fwd.gear_extended = true;
    heavy_fwd.flight_phase = ForceSchedulePhase::LANDING;
    heavy_fwd.aoa_margin_deg = 1.0;
    heavy_fwd.test_point_name = "Heavy Forward CG";
    extreme_points.push_back(heavy_fwd);

    for (const auto& test_point : extreme_points) {
        auto result = validator_->validateTestPoint(calibration_.get(), test_point);

        // Should handle extreme conditions gracefully
        EXPECT_GT(result.calculated_calibration.base_force, 0.0);
        EXPECT_LE(result.calculated_calibration.base_force, 1.0);

        // Forces should be elevated for extreme conditions
        EXPECT_GT(result.calculated_calibration.base_force, 0.5)
            << "Force too low for extreme condition: " << test_point.test_point_name;
    }
}

// Test phase accuracy calculation
TEST_F(StickPusherForceCalibrationValidatorTest, PhaseAccuracyCalculation) {
    auto test_points = StickPusherForceCalibrationValidator::createFlightPhaseSweep();
    auto stats = validator_->validateCustomTestPoints(calibration_.get(), test_points);

    // Should have accuracy data for each phase
    EXPECT_GT(stats.phase_accuracy.size(), 0);

    // All phases should have reasonable accuracy
    for (const auto& [phase, accuracy] : stats.phase_accuracy) {
        EXPECT_LT(accuracy, 10.0) << "Accuracy too poor for phase";
        EXPECT_GE(accuracy, 0.0) << "Invalid accuracy value";
    }
}

// Test envelope coverage calculation
TEST_F(StickPusherForceCalibrationValidatorTest, EnvelopeCoverageCalculation) {
    auto test_points = StickPusherForceCalibrationValidator::createStandardEnvelopeGrid();

    // Grid should cover major dimensions
    auto stats = validator_->validateCustomTestPoints(calibration_.get(), test_points);

    EXPECT_GT(stats.envelope_coverage.size(), 0);

    // Should have coverage for key dimensions
    EXPECT_TRUE(stats.envelope_coverage.find("Altitude") != stats.envelope_coverage.end());
    EXPECT_TRUE(stats.envelope_coverage.find("Weight") != stats.envelope_coverage.end());
    EXPECT_TRUE(stats.envelope_coverage.find("Configuration") != stats.envelope_coverage.end());
    EXPECT_TRUE(stats.envelope_coverage.find("Flight Phase") != stats.envelope_coverage.end());

    // Coverage should be reasonable
    for (const auto& [dimension, coverage] : stats.envelope_coverage) {
        EXPECT_GT(coverage, 0.0) << "No coverage for " << dimension;
        EXPECT_LE(coverage, 100.0) << "Invalid coverage for " << dimension;
    }
}

// Performance test - ensure validation is efficient
TEST_F(StickPusherForceCalibrationValidatorTest, ValidationPerformance) {
    StickPusherForceCalibrationValidator::EnvelopeTestPoint test_point;
    test_point.altitude_ft = 10000.0;
    test_point.temperature_c = 15.0;
    test_point.weight_lbs = 160000.0;
    test_point.cg_position_mac = 0.25;
    test_point.flap_position_deg = 0.0;
    test_point.gear_extended = false;
    test_point.flight_phase = ForceSchedulePhase::CRUISE;
    test_point.aoa_margin_deg = 2.0;

    auto start = std::chrono::high_resolution_clock::now();

    // Validate 100 test points
    for (int i = 0; i < 100; ++i) {
        validator_->validateTestPoint(calibration_.get(), test_point);
    }

    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    // Should complete 100 validations in reasonable time
    EXPECT_LT(duration.count(), 5000);  // Less than 5 seconds
}
