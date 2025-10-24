#include "sensor_environmental_envelope_validator.h"
#include "sensor_interface.h"
#include <gtest/gtest.h>
#include <memory>

using namespace ap;

class SensorEnvironmentalEnvelopeValidatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        validator_ = std::make_unique<SensorEnvironmentalEnvelopeValidator>();

        // Set up operational envelope for testing
        SensorEnvironmentalEnvelopeValidator::OperationalEnvelope envelope;
        envelope.min_altitude_ft = 0.0;
        envelope.max_altitude_ft = 40000.0;
        envelope.altitude_test_increment_ft = 10000.0;

        envelope.min_temperature_c = -50.0;
        envelope.max_temperature_c = 40.0;
        envelope.temperature_test_increment_c = 20.0;

        envelope.min_airspeed_knots = 100.0;
        envelope.max_airspeed_knots = 400.0;
        envelope.airspeed_test_increment_knots = 100.0;

        envelope.test_conditions = {
            EnvironmentalCondition::CALM,
            EnvironmentalCondition::LIGHT_TURBULENCE,
            EnvironmentalCondition::MODERATE_TURBULENCE,
            EnvironmentalCondition::ICING
        };

        validator_->setOperationalEnvelope(envelope);
    }

    // Helper function to create sensor data
    SensorData createSensorData(Knots airspeed, Feet altitude, double lat, double lon,
                                double pitch, double roll, double yaw) {
        SensorData data;
        data.airspeed_knots = airspeed;
        data.altitude_ft = altitude;
        data.gps_latitude_deg = lat;
        data.gps_longitude_deg = lon;
        data.attitude.pitch_deg = pitch;
        data.attitude.roll_deg = roll;
        data.attitude.yaw_deg = yaw;

        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.gps_valid = true;
        data.attitude_valid = true;

        return data;
    }

    std::unique_ptr<SensorEnvironmentalEnvelopeValidator> validator_;
};

/**
 * @test Validates basic instantiation and configuration
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, BasicInstantiation) {
    ASSERT_NE(validator_, nullptr);

    const auto& envelope = validator_->getOperationalEnvelope();
    EXPECT_EQ(envelope.min_altitude_ft, 0.0);
    EXPECT_EQ(envelope.max_altitude_ft, 40000.0);
}

/**
 * @test Validates sensor accuracy at sea level calm conditions
 * Section 3.4: Basic accuracy validation
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, SeaLevelCalmConditions) {
    // Create test point at sea level, calm conditions
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 0.0;
    test_point.temperature_c = 15.0; // Standard day
    test_point.airspeed_knots = 200.0;
    test_point.pressure_altitude_ft = 0.0;
    test_point.environmental_condition = EnvironmentalCondition::CALM;
    test_point.flight_phase = FlightPhase::CRUISE;
    test_point.test_sequence_number = 1;
    test_point.timestamp = std::chrono::steady_clock::now();

    // Create sensor data with minimal error
    auto sensor_data = createSensorData(200.5, 10.0, 37.7749, -122.4194, 0.5, 0.3, 90.2);
    auto reference_data = createSensorData(200.0, 0.0, 37.7749, -122.4194, 0.0, 0.0, 90.0);

    // Validate
    auto result = validator_->validateAtTestPoint(sensor_data, reference_data, test_point);

    // Verify results
    EXPECT_TRUE(result.airspeed_within_tolerance)
        << "Airspeed error: " << result.airspeed_error_knots << " knots";
    EXPECT_TRUE(result.altitude_within_tolerance)
        << "Altitude error: " << result.altitude_error_feet << " feet";
    EXPECT_TRUE(result.attitude_within_tolerance)
        << "Attitude errors: pitch=" << result.attitude_pitch_error_deg
        << ", roll=" << result.attitude_roll_error_deg
        << ", yaw=" << result.attitude_yaw_error_deg;

    EXPECT_TRUE(result.all_parameters_within_tolerance)
        << "Overall validation failed at sea level calm conditions";

    EXPECT_GT(result.overall_accuracy_score, 0.9)
        << "Accuracy score too low: " << result.overall_accuracy_score;

    EXPECT_TRUE(result.timing_compliant)
        << "Validation latency: " << result.validation_latency_ms << " ms";
}

/**
 * @test Validates sensor accuracy at high altitude
 * Section 3.4: Altitude envelope validation
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, HighAltitudeValidation) {
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 35000.0;
    test_point.temperature_c = -54.0; // ISA at 35,000 ft
    test_point.airspeed_knots = 300.0;
    test_point.pressure_altitude_ft = 35000.0;
    test_point.environmental_condition = EnvironmentalCondition::CALM;
    test_point.flight_phase = FlightPhase::CRUISE;
    test_point.test_sequence_number = 2;
    test_point.timestamp = std::chrono::steady_clock::now();

    // At high altitude, we expect slightly larger tolerances
    auto sensor_data = createSensorData(302.0, 35050.0, 37.7749, -122.4194, 1.0, 0.5, 90.5);
    auto reference_data = createSensorData(300.0, 35000.0, 37.7749, -122.4194, 0.0, 0.0, 90.0);

    auto result = validator_->validateAtTestPoint(sensor_data, reference_data, test_point);

    // Tolerances are adjusted for altitude per Section 3.2
    auto adjusted_tolerances = validator_->getEnvironmentalAdjustedTolerances(test_point);

    EXPECT_GT(adjusted_tolerances.airspeed_tolerance_knots,
              SensorAccuracyValidation::AIRSPEED_ACCURACY_TOLERANCE_KNOTS)
        << "Adjusted tolerance should be larger at high altitude";

    // Check that errors are within adjusted tolerances
    EXPECT_LE(result.airspeed_error_knots, adjusted_tolerances.airspeed_tolerance_knots)
        << "Airspeed error exceeds adjusted tolerance at high altitude";
    EXPECT_LE(result.altitude_error_feet, adjusted_tolerances.altitude_tolerance_feet)
        << "Altitude error exceeds adjusted tolerance at high altitude";
}

/**
 * @test Validates sensor accuracy in extreme cold temperature
 * Section 3.4: Temperature envelope validation
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, ExtremeColdTemperature) {
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 10000.0;
    test_point.temperature_c = -50.0; // Extreme cold
    test_point.airspeed_knots = 250.0;
    test_point.pressure_altitude_ft = 10000.0;
    test_point.environmental_condition = EnvironmentalCondition::CALM;
    test_point.flight_phase = FlightPhase::CRUISE;
    test_point.test_sequence_number = 3;
    test_point.timestamp = std::chrono::steady_clock::now();

    auto sensor_data = createSensorData(252.0, 10040.0, 37.7749, -122.4194, 0.8, 0.4, 90.3);
    auto reference_data = createSensorData(250.0, 10000.0, 37.7749, -122.4194, 0.0, 0.0, 90.0);

    auto result = validator_->validateAtTestPoint(sensor_data, reference_data, test_point);

    // Temperature affects sensor accuracy
    auto influence = validator_->calculateEnvironmentalInfluence(test_point);
    EXPECT_GT(influence.temperature_airspeed_factor, 1.0)
        << "Temperature should influence airspeed accuracy";

    // Should still be within adjusted tolerances
    EXPECT_TRUE(result.all_parameters_within_tolerance)
        << "Validation failed at extreme cold temperature";
}

/**
 * @test Validates sensor accuracy in extreme hot temperature
 * Section 3.4: Temperature envelope validation
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, ExtremeHotTemperature) {
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 2000.0;
    test_point.temperature_c = 40.0; // Extreme hot
    test_point.airspeed_knots = 150.0;
    test_point.pressure_altitude_ft = 2000.0;
    test_point.environmental_condition = EnvironmentalCondition::CALM;
    test_point.flight_phase = FlightPhase::CLIMB;
    test_point.test_sequence_number = 4;
    test_point.timestamp = std::chrono::steady_clock::now();

    auto sensor_data = createSensorData(151.5, 2030.0, 37.7749, -122.4194, 0.7, 0.3, 90.4);
    auto reference_data = createSensorData(150.0, 2000.0, 37.7749, -122.4194, 0.0, 0.0, 90.0);

    auto result = validator_->validateAtTestPoint(sensor_data, reference_data, test_point);

    EXPECT_TRUE(result.all_parameters_within_tolerance)
        << "Validation failed at extreme hot temperature";
}

/**
 * @test Validates sensor accuracy in light turbulence
 * Section 3.4: Environmental condition validation
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, LightTurbulenceConditions) {
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 20000.0;
    test_point.temperature_c = -25.0;
    test_point.airspeed_knots = 280.0;
    test_point.pressure_altitude_ft = 20000.0;
    test_point.environmental_condition = EnvironmentalCondition::LIGHT_TURBULENCE;
    test_point.flight_phase = FlightPhase::CRUISE;
    test_point.test_sequence_number = 5;
    test_point.timestamp = std::chrono::steady_clock::now();

    // Turbulence introduces more variability
    auto sensor_data = createSensorData(283.0, 20080.0, 37.7749, -122.4194, 2.0, 1.5, 91.0);
    auto reference_data = createSensorData(280.0, 20000.0, 37.7749, -122.4194, 0.0, 0.0, 90.0);

    auto result = validator_->validateAtTestPoint(sensor_data, reference_data, test_point);

    // Check turbulence influence
    auto influence = validator_->calculateEnvironmentalInfluence(test_point);
    EXPECT_GT(influence.turbulence_accuracy_degradation, 0.0)
        << "Turbulence should degrade accuracy";

    // Adjusted tolerances should account for turbulence
    auto adjusted_tolerances = validator_->getEnvironmentalAdjustedTolerances(test_point);
    EXPECT_GT(adjusted_tolerances.airspeed_tolerance_knots,
              SensorAccuracyValidation::AIRSPEED_ACCURACY_TOLERANCE_KNOTS)
        << "Turbulence should increase tolerance";
}

/**
 * @test Validates sensor accuracy in moderate turbulence
 * Section 3.4: Environmental condition validation
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, ModerateTurbulenceConditions) {
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 25000.0;
    test_point.temperature_c = -35.0;
    test_point.airspeed_knots = 290.0;
    test_point.pressure_altitude_ft = 25000.0;
    test_point.environmental_condition = EnvironmentalCondition::MODERATE_TURBULENCE;
    test_point.flight_phase = FlightPhase::CRUISE;
    test_point.test_sequence_number = 6;
    test_point.timestamp = std::chrono::steady_clock::now();

    // Moderate turbulence - larger errors expected
    auto sensor_data = createSensorData(295.0, 25120.0, 37.7749, -122.4194, 3.0, 2.5, 92.0);
    auto reference_data = createSensorData(290.0, 25000.0, 37.7749, -122.4194, 0.0, 0.0, 90.0);

    auto result = validator_->validateAtTestPoint(sensor_data, reference_data, test_point);

    auto influence = validator_->calculateEnvironmentalInfluence(test_point);
    EXPECT_GT(influence.turbulence_accuracy_degradation, 0.05)
        << "Moderate turbulence should have significant degradation";

    // Should still pass with adjusted tolerances
    EXPECT_TRUE(result.all_parameters_within_tolerance)
        << "Validation failed in moderate turbulence";
}

/**
 * @test Validates sensor accuracy in severe turbulence
 * Section 3.4: Environmental condition validation
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, SevereTurbulenceConditions) {
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 30000.0;
    test_point.temperature_c = -45.0;
    test_point.airspeed_knots = 300.0;
    test_point.pressure_altitude_ft = 30000.0;
    test_point.environmental_condition = EnvironmentalCondition::SEVERE_TURBULENCE;
    test_point.flight_phase = FlightPhase::CRUISE;
    test_point.test_sequence_number = 7;
    test_point.timestamp = std::chrono::steady_clock::now();

    // Severe turbulence - much larger errors
    auto sensor_data = createSensorData(308.0, 30180.0, 37.7749, -122.4194, 5.0, 4.0, 94.0);
    auto reference_data = createSensorData(300.0, 30000.0, 37.7749, -122.4194, 0.0, 0.0, 90.0);

    auto result = validator_->validateAtTestPoint(sensor_data, reference_data, test_point);

    auto influence = validator_->calculateEnvironmentalInfluence(test_point);
    EXPECT_GT(influence.turbulence_accuracy_degradation, 0.15)
        << "Severe turbulence should have major degradation";

    // Adjusted tolerances should be significantly larger
    auto adjusted_tolerances = validator_->getEnvironmentalAdjustedTolerances(test_point);
    EXPECT_GT(adjusted_tolerances.attitude_tolerance_degrees, 4.0)
        << "Attitude tolerance should be significantly larger in severe turbulence";
}

/**
 * @test Validates sensor accuracy in icing conditions
 * Section 3.4: Icing condition validation
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, IcingConditions) {
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 15000.0;
    test_point.temperature_c = -10.0; // Icing temperature range
    test_point.airspeed_knots = 220.0;
    test_point.pressure_altitude_ft = 15000.0;
    test_point.environmental_condition = EnvironmentalCondition::ICING;
    test_point.flight_phase = FlightPhase::CLIMB;
    test_point.test_sequence_number = 8;
    test_point.timestamp = std::chrono::steady_clock::now();

    // Icing affects pitot-static system
    auto sensor_data = createSensorData(224.0, 15060.0, 37.7749, -122.4194, 1.2, 0.8, 90.6);
    auto reference_data = createSensorData(220.0, 15000.0, 37.7749, -122.4194, 0.0, 0.0, 90.0);

    auto result = validator_->validateAtTestPoint(sensor_data, reference_data, test_point);

    // Check icing influence
    auto influence = validator_->calculateEnvironmentalInfluence(test_point);
    EXPECT_GT(influence.icing_pitot_degradation, 0.0)
        << "Icing should degrade pitot-static system accuracy";

    EXPECT_TRUE(result.all_parameters_within_tolerance)
        << "Validation failed in icing conditions";
}

/**
 * @test Validates test point grid generation
 * Section 3.4: Full envelope coverage
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, TestPointGridGeneration) {
    auto test_points = validator_->generateTestPointGrid();

    EXPECT_GT(test_points.size(), 0)
        << "Test point grid should not be empty";

    // Check altitude coverage
    bool has_low_altitude = false;
    bool has_high_altitude = false;
    bool has_calm_condition = false;
    bool has_turbulence_condition = false;
    bool has_icing_condition = false;

    for (const auto& point : test_points) {
        if (point.altitude_ft < 5000.0) has_low_altitude = true;
        if (point.altitude_ft > 30000.0) has_high_altitude = true;
        if (point.environmental_condition == EnvironmentalCondition::CALM) has_calm_condition = true;
        if (point.environmental_condition == EnvironmentalCondition::MODERATE_TURBULENCE) has_turbulence_condition = true;
        if (point.environmental_condition == EnvironmentalCondition::ICING) has_icing_condition = true;
    }

    EXPECT_TRUE(has_low_altitude) << "Grid should include low altitude points";
    EXPECT_TRUE(has_high_altitude) << "Grid should include high altitude points";
    EXPECT_TRUE(has_calm_condition) << "Grid should include calm conditions";
    EXPECT_TRUE(has_turbulence_condition) << "Grid should include turbulence conditions";
    EXPECT_TRUE(has_icing_condition) << "Grid should include icing conditions";
}

/**
 * @test Validates envelope coverage statistics calculation
 * Section 3.4: Coverage metrics
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, EnvelopeCoverageStatistics) {
    std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult> test_results;

    // Create sample test results
    for (int i = 0; i < 100; ++i) {
        SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
        test_point.altitude_ft = i * 400.0;
        test_point.temperature_c = -40.0 + i * 0.8;
        test_point.airspeed_knots = 150.0 + i * 2.0;
        test_point.environmental_condition = (i % 4 == 0) ? EnvironmentalCondition::CALM :
                                            (i % 4 == 1) ? EnvironmentalCondition::LIGHT_TURBULENCE :
                                            (i % 4 == 2) ? EnvironmentalCondition::MODERATE_TURBULENCE :
                                            EnvironmentalCondition::ICING;
        test_point.flight_phase = FlightPhase::CRUISE;
        test_point.test_sequence_number = i;

        SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult result;
        result.test_point = test_point;
        result.airspeed_error_knots = 1.0 + (i % 10) * 0.1;
        result.altitude_error_feet = 20.0 + (i % 10) * 2.0;
        result.gps_position_error_meters = 3.0 + (i % 10) * 0.3;
        result.attitude_pitch_error_deg = 0.5 + (i % 10) * 0.1;
        result.attitude_roll_error_deg = 0.5 + (i % 10) * 0.1;
        result.attitude_yaw_error_deg = 0.5 + (i % 10) * 0.1;
        result.all_parameters_within_tolerance = (i % 20 != 0); // 95% pass rate
        result.overall_accuracy_score = result.all_parameters_within_tolerance ? 1.0 : 0.5;
        result.timing_compliant = true;

        test_results.push_back(result);
    }

    auto stats = validator_->calculateEnvelopeCoverage(test_results);

    EXPECT_EQ(stats.total_test_points, 100);
    EXPECT_GE(stats.test_points_passed, 90) << "Should have at least 90% pass rate";
    EXPECT_GT(stats.pass_rate_percent, 90.0);

    EXPECT_GT(stats.altitude_ranges_tested, 0);
    EXPECT_GT(stats.temperature_ranges_tested, 0);
    EXPECT_GT(stats.airspeed_ranges_tested, 0);
    EXPECT_GT(stats.environmental_conditions_tested, 0);

    EXPECT_GT(stats.max_airspeed_error_knots, 0.0);
    EXPECT_GT(stats.avg_airspeed_error_knots, 0.0);
}

/**
 * @test Validates Section 3.4 compliance assessment
 * Section 3.4: Certification compliance
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, Section34ComplianceAssessment) {
    std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult> test_results;

    // Create comprehensive test results that meet Section 3.4 requirements
    for (int i = 0; i < 200; ++i) {
        SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
        test_point.altitude_ft = (i % 10) * 4000.0;
        test_point.temperature_c = -50.0 + (i % 20) * 4.5;
        test_point.airspeed_knots = 100.0 + (i % 10) * 30.0;
        test_point.environmental_condition = static_cast<EnvironmentalCondition>(i % 4);
        test_point.flight_phase = FlightPhase::CRUISE;
        test_point.test_sequence_number = i;

        SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult result;
        result.test_point = test_point;
        result.airspeed_error_knots = 1.5; // Within tolerance
        result.altitude_error_feet = 30.0; // Within tolerance
        result.gps_position_error_meters = 5.0; // Within tolerance
        result.attitude_pitch_error_deg = 1.0;
        result.attitude_roll_error_deg = 1.0;
        result.attitude_yaw_error_deg = 1.0;
        result.all_parameters_within_tolerance = (i % 25 != 0); // 96% pass rate
        result.overall_accuracy_score = result.all_parameters_within_tolerance ? 1.0 : 0.8;
        result.timing_compliant = true;

        test_results.push_back(result);
    }

    auto stats = validator_->calculateEnvelopeCoverage(test_results);

    EXPECT_TRUE(stats.meets_section_3_4_criteria)
        << "Should meet Section 3.4 criteria with comprehensive test coverage";

    EXPECT_GT(stats.pass_rate_percent, 95.0)
        << "Pass rate should exceed 95%";

    EXPECT_GT(stats.envelope_coverage_percent, 50.0)
        << "Envelope coverage should be substantial";

    // Verify certification reports can be generated
    bool cert_report_generated = validator_->generateCertificationReport(
        test_results, "/tmp/test_certification_report.txt");
    EXPECT_TRUE(cert_report_generated)
        << "Should be able to generate certification report";

    bool hil_report_generated = validator_->generateHILTestReport(
        test_results, "/tmp/test_hil_report.txt");
    EXPECT_TRUE(hil_report_generated)
        << "Should be able to generate HIL test report";
}

/**
 * @test Validates GPS position error calculation
 * Section 3.4: GPS accuracy validation
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, GPSPositionErrorCalculation) {
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 10000.0;
    test_point.temperature_c = 0.0;
    test_point.airspeed_knots = 250.0;
    test_point.pressure_altitude_ft = 10000.0;
    test_point.environmental_condition = EnvironmentalCondition::CALM;
    test_point.flight_phase = FlightPhase::CRUISE;
    test_point.test_sequence_number = 100;

    // Create positions that are 100m apart
    auto sensor_data = createSensorData(250.0, 10000.0,
        37.77500, -122.41940, 0.0, 0.0, 90.0); // Slightly offset position
    auto reference_data = createSensorData(250.0, 10000.0,
        37.77490, -122.41930, 0.0, 0.0, 90.0);

    auto result = validator_->validateAtTestPoint(sensor_data, reference_data, test_point);

    // GPS error should be calculated correctly
    EXPECT_GT(result.gps_position_error_meters, 0.0)
        << "GPS position error should be detected";

    EXPECT_LT(result.gps_position_error_meters, 50.0)
        << "GPS position error should be reasonable for small offset";
}

/**
 * @test Validates environmental influence factor calculation
 * Section 3.4: Environmental effects modeling
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, EnvironmentalInfluenceFactors) {
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 30000.0; // High altitude
    test_point.temperature_c = -50.0; // Extreme cold
    test_point.airspeed_knots = 300.0;
    test_point.pressure_altitude_ft = 30000.0;
    test_point.environmental_condition = EnvironmentalCondition::SEVERE_TURBULENCE;
    test_point.flight_phase = FlightPhase::CRUISE;

    auto influence = validator_->calculateEnvironmentalInfluence(test_point);

    // Altitude should affect accuracy
    EXPECT_GT(influence.altitude_airspeed_factor, 1.0)
        << "High altitude should increase error factor";

    // Temperature should affect accuracy
    EXPECT_GT(influence.temperature_airspeed_factor, 1.0)
        << "Extreme temperature should increase error factor";

    // Severe turbulence should degrade accuracy
    EXPECT_GT(influence.turbulence_accuracy_degradation, 0.15)
        << "Severe turbulence should significantly degrade accuracy";

    // Pressure should affect accuracy at high altitude
    EXPECT_GT(influence.pressure_altitude_factor, 1.0)
        << "Low pressure at high altitude should increase error factor";
}

/**
 * @test Validates test history management
 * Section 3.4: Test result tracking
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, TestHistoryManagement) {
    // Add multiple test results
    for (int i = 0; i < 10; ++i) {
        SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
        test_point.altitude_ft = i * 1000.0;
        test_point.temperature_c = 15.0 - i * 2.0;
        test_point.airspeed_knots = 200.0 + i * 10.0;
        test_point.environmental_condition = EnvironmentalCondition::CALM;
        test_point.flight_phase = FlightPhase::CRUISE;
        test_point.test_sequence_number = i;

        auto sensor_data = createSensorData(
            test_point.airspeed_knots, test_point.altitude_ft,
            37.7749, -122.4194, 0.0, 0.0, 90.0);

        SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult result;
        result.test_point = test_point;
        result.all_parameters_within_tolerance = true;

        validator_->addTestResult(result);
    }

    auto all_results = validator_->getAllTestResults();
    EXPECT_EQ(all_results.size(), 10) << "Should have 10 test results in history";

    // Test filtering by condition
    auto calm_results = validator_->getResultsForCondition(EnvironmentalCondition::CALM);
    EXPECT_EQ(calm_results.size(), 10) << "All results should be calm conditions";

    // Test filtering by flight phase
    auto cruise_results = validator_->getResultsForFlightPhase(FlightPhase::CRUISE);
    EXPECT_EQ(cruise_results.size(), 10) << "All results should be cruise phase";

    // Clear history
    validator_->clearTestHistory();
    auto cleared_results = validator_->getAllTestResults();
    EXPECT_EQ(cleared_results.size(), 0) << "History should be empty after clear";
}

/**
 * @test Integration test: Validates complete envelope sweep
 * Section 3.4: Full envelope validation
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, CompleteEnvelopeSweepIntegration) {
    // This test demonstrates the complete validation workflow
    // across the operational envelope

    std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult> all_results;

    // Sweep altitude
    for (Feet alt = 0.0; alt <= 40000.0; alt += 10000.0) {
        SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
        test_point.altitude_ft = alt;
        test_point.temperature_c = 15.0 - (alt / 1000.0) * 2.0; // Standard lapse rate
        test_point.airspeed_knots = 250.0;
        test_point.pressure_altitude_ft = alt;
        test_point.environmental_condition = EnvironmentalCondition::CALM;
        test_point.flight_phase = FlightPhase::CRUISE;
        test_point.test_sequence_number = static_cast<int>(alt / 10000.0);
        test_point.timestamp = std::chrono::steady_clock::now();

        auto sensor_data = createSensorData(251.0, alt + 30.0, 37.7749, -122.4194, 0.5, 0.3, 90.1);
        auto reference_data = createSensorData(250.0, alt, 37.7749, -122.4194, 0.0, 0.0, 90.0);

        auto result = validator_->validateAtTestPoint(sensor_data, reference_data, test_point);
        all_results.push_back(result);
    }

    // Calculate coverage
    auto stats = validator_->calculateEnvelopeCoverage(all_results);

    EXPECT_GT(stats.total_test_points, 0) << "Should have test points";
    EXPECT_GT(stats.altitude_ranges_tested, 0) << "Should have altitude coverage";

    // All test points should pass with reasonable sensor data
    EXPECT_GT(stats.pass_rate_percent, 90.0)
        << "Most test points should pass with good sensor data";
}

/**
 * @test Validates adjusted tolerances calculation
 * Section 3.4: Environmental tolerance adjustments
 */
TEST_F(SensorEnvironmentalEnvelopeValidatorTest, AdjustedTolerancesCalculation) {
    // Test at different environmental conditions

    // Calm conditions at sea level
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint calm_point;
    calm_point.altitude_ft = 0.0;
    calm_point.temperature_c = 15.0;
    calm_point.environmental_condition = EnvironmentalCondition::CALM;

    auto calm_tolerances = validator_->getEnvironmentalAdjustedTolerances(calm_point);

    // High altitude with turbulence
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint high_turb_point;
    high_turb_point.altitude_ft = 35000.0;
    high_turb_point.temperature_c = -54.0;
    high_turb_point.environmental_condition = EnvironmentalCondition::SEVERE_TURBULENCE;

    auto high_turb_tolerances = validator_->getEnvironmentalAdjustedTolerances(high_turb_point);

    // Tolerances should be larger at high altitude with turbulence
    EXPECT_GT(high_turb_tolerances.airspeed_tolerance_knots, calm_tolerances.airspeed_tolerance_knots)
        << "Airspeed tolerance should be larger at high altitude with turbulence";
    EXPECT_GT(high_turb_tolerances.altitude_tolerance_feet, calm_tolerances.altitude_tolerance_feet)
        << "Altitude tolerance should be larger at high altitude with turbulence";
    EXPECT_GT(high_turb_tolerances.attitude_tolerance_degrees, calm_tolerances.attitude_tolerance_degrees)
        << "Attitude tolerance should be larger at high altitude with turbulence";
}

// Main function for running tests
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
