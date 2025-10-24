/**
 * @file sensor_environmental_envelope_validation_example.cpp
 * @brief Example demonstrating sensor accuracy validation across full operational envelope
 *
 * This example shows how to use the SensorEnvironmentalEnvelopeValidator to
 * validate sensor accuracy under all environmental conditions per DO-178C
 * Section 3.4 requirements.
 *
 * Demonstrates:
 * - Validation across altitude ranges (0-50,000 ft)
 * - Validation across temperature ranges (-55°C to +50°C)
 * - Validation across airspeed ranges
 * - Validation in turbulence conditions
 * - Validation in icing conditions
 * - Generation of certification reports
 * - HIL test execution
 */

#include "sensor_environmental_envelope_validator.h"
#include "sensor_interface.h"
#include "hil_sensor_simulation.h"
#include <iostream>
#include <iomanip>

using namespace ap;

void printSectionHeader(const std::string& title) {
    std::cout << "\n" << std::string(60, '=') << "\n";
    std::cout << title << "\n";
    std::cout << std::string(60, '=') << "\n\n";
}

void printTestResult(const SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult& result) {
    std::cout << "Test Point #" << result.test_point.test_sequence_number << ": "
              << (result.all_parameters_within_tolerance ? "PASS" : "FAIL") << "\n";
    std::cout << "  Altitude: " << std::fixed << std::setprecision(0) << result.test_point.altitude_ft << " ft\n";
    std::cout << "  Temperature: " << std::fixed << std::setprecision(1) << result.test_point.temperature_c << " °C\n";
    std::cout << "  Airspeed: " << std::fixed << std::setprecision(0) << result.test_point.airspeed_knots << " knots\n";
    std::cout << "  Airspeed Error: " << std::fixed << std::setprecision(2) << result.airspeed_error_knots << " knots\n";
    std::cout << "  Altitude Error: " << std::fixed << std::setprecision(1) << result.altitude_error_feet << " ft\n";
    std::cout << "  GPS Error: " << std::fixed << std::setprecision(2) << result.gps_position_error_meters << " m\n";
    std::cout << "  Validation Latency: " << std::fixed << std::setprecision(2) << result.validation_latency_ms << " ms\n";
    std::cout << "  Overall Score: " << std::fixed << std::setprecision(2) << result.overall_accuracy_score << "\n\n";
}

/**
 * @brief Example 1: Basic envelope validation at specific test point
 */
void example1_BasicTestPointValidation() {
    printSectionHeader("Example 1: Basic Test Point Validation");

    // Create validator
    SensorEnvironmentalEnvelopeValidator validator;

    // Create test point at cruise altitude in calm conditions
    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 35000.0;
    test_point.temperature_c = -54.0; // Standard temp at FL350
    test_point.airspeed_knots = 300.0;
    test_point.pressure_altitude_ft = 35000.0;
    test_point.environmental_condition = EnvironmentalCondition::CALM;
    test_point.flight_phase = FlightPhase::CRUISE;
    test_point.test_sequence_number = 1;
    test_point.test_point_id = "TP_CRUISE_FL350";
    test_point.timestamp = std::chrono::steady_clock::now();

    // Create simulated sensor data
    SensorData sensor_data;
    sensor_data.airspeed_knots = 302.0; // Slight error
    sensor_data.altitude_ft = 35050.0; // Slight error
    sensor_data.gps_latitude_deg = 37.7749;
    sensor_data.gps_longitude_deg = -122.4194;
    sensor_data.attitude.pitch_deg = 1.0;
    sensor_data.attitude.roll_deg = 0.5;
    sensor_data.attitude.yaw_deg = 90.5;
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.gps_valid = true;
    sensor_data.attitude_valid = true;

    // Create reference data (ground truth)
    SensorData reference_data;
    reference_data.airspeed_knots = 300.0;
    reference_data.altitude_ft = 35000.0;
    reference_data.gps_latitude_deg = 37.7749;
    reference_data.gps_longitude_deg = -122.4194;
    reference_data.attitude.pitch_deg = 0.0;
    reference_data.attitude.roll_deg = 0.0;
    reference_data.attitude.yaw_deg = 90.0;
    reference_data.airspeed_valid = true;
    reference_data.altitude_valid = true;
    reference_data.gps_valid = true;
    reference_data.attitude_valid = true;

    // Validate at this test point
    auto result = validator.validateAtTestPoint(sensor_data, reference_data, test_point);

    printTestResult(result);

    // Show environmental adjustments
    auto adjusted_tolerances = validator.getEnvironmentalAdjustedTolerances(test_point);
    std::cout << "Environmental Adjustments:\n";
    std::cout << "  Airspeed Tolerance: " << adjusted_tolerances.airspeed_tolerance_knots << " knots\n";
    std::cout << "  Altitude Tolerance: " << adjusted_tolerances.altitude_tolerance_feet << " ft\n";
    std::cout << "  GPS Tolerance: " << adjusted_tolerances.gps_tolerance_meters << " m\n";
    std::cout << "  Attitude Tolerance: " << adjusted_tolerances.attitude_tolerance_degrees << " deg\n";
}

/**
 * @brief Example 2: Altitude range validation
 */
void example2_AltitudeRangeValidation() {
    printSectionHeader("Example 2: Altitude Range Validation");

    SensorEnvironmentalEnvelopeValidator validator;

    std::cout << "Validating sensor accuracy from 0 to 40,000 ft...\n\n";

    int passed = 0;
    int total = 0;

    // Sweep through altitude range
    for (Feet altitude = 0.0; altitude <= 40000.0; altitude += 5000.0) {
        SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
        test_point.altitude_ft = altitude;
        test_point.temperature_c = 15.0 - (altitude / 1000.0) * 2.0; // ISA lapse rate
        test_point.airspeed_knots = 250.0;
        test_point.pressure_altitude_ft = altitude;
        test_point.environmental_condition = EnvironmentalCondition::CALM;
        test_point.flight_phase = FlightPhase::CRUISE;
        test_point.test_sequence_number = static_cast<int>(altitude / 5000.0);

        // Simulate sensor data with small error
        SensorData sensor_data;
        sensor_data.airspeed_knots = 251.5;
        sensor_data.altitude_ft = altitude + 30.0;
        sensor_data.gps_latitude_deg = 37.7749;
        sensor_data.gps_longitude_deg = -122.4194;
        sensor_data.attitude.pitch_deg = 0.5;
        sensor_data.attitude.roll_deg = 0.3;
        sensor_data.attitude.yaw_deg = 90.2;
        sensor_data.airspeed_valid = true;
        sensor_data.altitude_valid = true;
        sensor_data.gps_valid = true;
        sensor_data.attitude_valid = true;

        SensorData reference_data;
        reference_data.airspeed_knots = 250.0;
        reference_data.altitude_ft = altitude;
        reference_data.gps_latitude_deg = 37.7749;
        reference_data.gps_longitude_deg = -122.4194;
        reference_data.attitude.pitch_deg = 0.0;
        reference_data.attitude.roll_deg = 0.0;
        reference_data.attitude.yaw_deg = 90.0;
        reference_data.airspeed_valid = true;
        reference_data.altitude_valid = true;
        reference_data.gps_valid = true;
        reference_data.attitude_valid = true;

        auto result = validator.validateAtTestPoint(sensor_data, reference_data, test_point);

        std::cout << std::setw(8) << altitude << " ft: "
                  << (result.all_parameters_within_tolerance ? "PASS" : "FAIL")
                  << " (IAS err: " << std::fixed << std::setprecision(2) << result.airspeed_error_knots << " kts, "
                  << "Alt err: " << result.altitude_error_feet << " ft)\n";

        total++;
        if (result.all_parameters_within_tolerance) passed++;
    }

    std::cout << "\nAltitude Range Validation Results:\n";
    std::cout << "  Passed: " << passed << "/" << total << " ("
              << std::fixed << std::setprecision(1) << (passed * 100.0 / total) << "%)\n";
}

/**
 * @brief Example 3: Temperature range validation
 */
void example3_TemperatureRangeValidation() {
    printSectionHeader("Example 3: Temperature Range Validation");

    SensorEnvironmentalEnvelopeValidator validator;

    std::cout << "Validating sensor accuracy from -55°C to +40°C...\n\n";

    int passed = 0;
    int total = 0;

    for (double temperature = -55.0; temperature <= 40.0; temperature += 15.0) {
        SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
        test_point.altitude_ft = 10000.0;
        test_point.temperature_c = temperature;
        test_point.airspeed_knots = 250.0;
        test_point.pressure_altitude_ft = 10000.0;
        test_point.environmental_condition = EnvironmentalCondition::CALM;
        test_point.flight_phase = FlightPhase::CRUISE;
        test_point.test_sequence_number = static_cast<int>((temperature + 55.0) / 15.0);

        SensorData sensor_data;
        sensor_data.airspeed_knots = 251.8;
        sensor_data.altitude_ft = 10035.0;
        sensor_data.gps_latitude_deg = 37.7749;
        sensor_data.gps_longitude_deg = -122.4194;
        sensor_data.attitude.pitch_deg = 0.6;
        sensor_data.attitude.roll_deg = 0.4;
        sensor_data.attitude.yaw_deg = 90.3;
        sensor_data.airspeed_valid = true;
        sensor_data.altitude_valid = true;
        sensor_data.gps_valid = true;
        sensor_data.attitude_valid = true;

        SensorData reference_data;
        reference_data.airspeed_knots = 250.0;
        reference_data.altitude_ft = 10000.0;
        reference_data.gps_latitude_deg = 37.7749;
        reference_data.gps_longitude_deg = -122.4194;
        reference_data.attitude.pitch_deg = 0.0;
        reference_data.attitude.roll_deg = 0.0;
        reference_data.attitude.yaw_deg = 90.0;
        reference_data.airspeed_valid = true;
        reference_data.altitude_valid = true;
        reference_data.gps_valid = true;
        reference_data.attitude_valid = true;

        auto result = validator.validateAtTestPoint(sensor_data, reference_data, test_point);

        std::cout << std::setw(6) << std::fixed << std::setprecision(0) << temperature << " °C: "
                  << (result.all_parameters_within_tolerance ? "PASS" : "FAIL")
                  << " (IAS err: " << std::fixed << std::setprecision(2) << result.airspeed_error_knots << " kts)\n";

        total++;
        if (result.all_parameters_within_tolerance) passed++;
    }

    std::cout << "\nTemperature Range Validation Results:\n";
    std::cout << "  Passed: " << passed << "/" << total << " ("
              << std::fixed << std::setprecision(1) << (passed * 100.0 / total) << "%)\n";
}

/**
 * @brief Example 4: Turbulence condition validation
 */
void example4_TurbulenceValidation() {
    printSectionHeader("Example 4: Turbulence Condition Validation");

    SensorEnvironmentalEnvelopeValidator validator;

    struct TurbulenceTest {
        EnvironmentalCondition condition;
        std::string name;
        double airspeed_error;
        double altitude_error;
        double attitude_error;
    };

    std::vector<TurbulenceTest> turbulence_tests = {
        {EnvironmentalCondition::CALM, "Calm", 1.5, 30.0, 0.5},
        {EnvironmentalCondition::LIGHT_TURBULENCE, "Light Turbulence", 2.5, 50.0, 1.5},
        {EnvironmentalCondition::MODERATE_TURBULENCE, "Moderate Turbulence", 4.0, 80.0, 2.5},
        {EnvironmentalCondition::SEVERE_TURBULENCE, "Severe Turbulence", 6.0, 120.0, 4.0}
    };

    std::cout << "Validating sensor accuracy in different turbulence levels...\n\n";

    for (const auto& test : turbulence_tests) {
        SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
        test_point.altitude_ft = 25000.0;
        test_point.temperature_c = -35.0;
        test_point.airspeed_knots = 290.0;
        test_point.pressure_altitude_ft = 25000.0;
        test_point.environmental_condition = test.condition;
        test_point.flight_phase = FlightPhase::CRUISE;
        test_point.test_sequence_number = static_cast<int>(test.condition);

        SensorData sensor_data;
        sensor_data.airspeed_knots = 290.0 + test.airspeed_error;
        sensor_data.altitude_ft = 25000.0 + test.altitude_error;
        sensor_data.gps_latitude_deg = 37.7749;
        sensor_data.gps_longitude_deg = -122.4194;
        sensor_data.attitude.pitch_deg = test.attitude_error;
        sensor_data.attitude.roll_deg = test.attitude_error * 0.8;
        sensor_data.attitude.yaw_deg = 90.0 + test.attitude_error;
        sensor_data.airspeed_valid = true;
        sensor_data.altitude_valid = true;
        sensor_data.gps_valid = true;
        sensor_data.attitude_valid = true;

        SensorData reference_data;
        reference_data.airspeed_knots = 290.0;
        reference_data.altitude_ft = 25000.0;
        reference_data.gps_latitude_deg = 37.7749;
        reference_data.gps_longitude_deg = -122.4194;
        reference_data.attitude.pitch_deg = 0.0;
        reference_data.attitude.roll_deg = 0.0;
        reference_data.attitude.yaw_deg = 90.0;
        reference_data.airspeed_valid = true;
        reference_data.altitude_valid = true;
        reference_data.gps_valid = true;
        reference_data.attitude_valid = true;

        auto result = validator.validateAtTestPoint(sensor_data, reference_data, test_point);

        auto adjusted_tolerances = validator.getEnvironmentalAdjustedTolerances(test_point);

        std::cout << std::left << std::setw(20) << test.name << ": "
                  << (result.all_parameters_within_tolerance ? "PASS" : "FAIL") << "\n";
        std::cout << "  Airspeed Error: " << std::fixed << std::setprecision(2)
                  << result.airspeed_error_knots << " kts (tolerance: "
                  << adjusted_tolerances.airspeed_tolerance_knots << " kts)\n";
        std::cout << "  Attitude Error: " << std::fixed << std::setprecision(2)
                  << result.attitude_pitch_error_deg << " deg (tolerance: "
                  << adjusted_tolerances.attitude_tolerance_degrees << " deg)\n\n";
    }
}

/**
 * @brief Example 5: Icing condition validation
 */
void example5_IcingConditionValidation() {
    printSectionHeader("Example 5: Icing Condition Validation");

    SensorEnvironmentalEnvelopeValidator validator;

    std::cout << "Validating sensor accuracy in icing conditions...\n\n";

    SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
    test_point.altitude_ft = 15000.0; // Typical icing altitude
    test_point.temperature_c = -10.0; // Icing temperature range
    test_point.airspeed_knots = 220.0;
    test_point.pressure_altitude_ft = 15000.0;
    test_point.environmental_condition = EnvironmentalCondition::ICING;
    test_point.flight_phase = FlightPhase::CLIMB;
    test_point.test_sequence_number = 1;

    // Icing affects pitot-static system
    SensorData sensor_data;
    sensor_data.airspeed_knots = 224.5; // Larger error due to icing
    sensor_data.altitude_ft = 15065.0;
    sensor_data.gps_latitude_deg = 37.7749;
    sensor_data.gps_longitude_deg = -122.4194;
    sensor_data.attitude.pitch_deg = 1.2;
    sensor_data.attitude.roll_deg = 0.8;
    sensor_data.attitude.yaw_deg = 90.6;
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.gps_valid = true;
    sensor_data.attitude_valid = true;

    SensorData reference_data;
    reference_data.airspeed_knots = 220.0;
    reference_data.altitude_ft = 15000.0;
    reference_data.gps_latitude_deg = 37.7749;
    reference_data.gps_longitude_deg = -122.4194;
    reference_data.attitude.pitch_deg = 0.0;
    reference_data.attitude.roll_deg = 0.0;
    reference_data.attitude.yaw_deg = 90.0;
    reference_data.airspeed_valid = true;
    reference_data.altitude_valid = true;
    reference_data.gps_valid = true;
    reference_data.attitude_valid = true;

    auto result = validator.validateAtTestPoint(sensor_data, reference_data, test_point);

    std::cout << "Icing Condition Validation: "
              << (result.all_parameters_within_tolerance ? "PASS" : "FAIL") << "\n\n";

    printTestResult(result);

    auto influence = validator.calculateEnvironmentalInfluence(test_point);
    std::cout << "Icing Influence Factors:\n";
    std::cout << "  Pitot Degradation: " << std::fixed << std::setprecision(2)
              << influence.icing_pitot_degradation * 100.0 << "%\n";
    std::cout << "  Probe Degradation: " << std::fixed << std::setprecision(2)
              << influence.icing_probe_degradation * 100.0 << "%\n";
}

/**
 * @brief Example 6: Generate certification report
 */
void example6_CertificationReport() {
    printSectionHeader("Example 6: Certification Report Generation");

    SensorEnvironmentalEnvelopeValidator validator;

    // Run comprehensive test suite
    std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult> test_results;

    std::cout << "Running comprehensive envelope test suite...\n";

    // Generate test points across envelope
    int test_count = 0;
    for (Feet alt = 0.0; alt <= 40000.0; alt += 10000.0) {
        for (double temp = -50.0; temp <= 40.0; temp += 30.0) {
            for (int cond = 0; cond < 3; cond++) {
                SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint test_point;
                test_point.altitude_ft = alt;
                test_point.temperature_c = temp;
                test_point.airspeed_knots = 250.0;
                test_point.pressure_altitude_ft = alt;
                test_point.environmental_condition = static_cast<EnvironmentalCondition>(cond);
                test_point.flight_phase = FlightPhase::CRUISE;
                test_point.test_sequence_number = test_count++;

                SensorData sensor_data;
                sensor_data.airspeed_knots = 251.5;
                sensor_data.altitude_ft = alt + 35.0;
                sensor_data.gps_latitude_deg = 37.7749;
                sensor_data.gps_longitude_deg = -122.4194;
                sensor_data.attitude.pitch_deg = 0.8;
                sensor_data.attitude.roll_deg = 0.5;
                sensor_data.attitude.yaw_deg = 90.4;
                sensor_data.airspeed_valid = true;
                sensor_data.altitude_valid = true;
                sensor_data.gps_valid = true;
                sensor_data.attitude_valid = true;

                SensorData reference_data;
                reference_data.airspeed_knots = 250.0;
                reference_data.altitude_ft = alt;
                reference_data.gps_latitude_deg = 37.7749;
                reference_data.gps_longitude_deg = -122.4194;
                reference_data.attitude.pitch_deg = 0.0;
                reference_data.attitude.roll_deg = 0.0;
                reference_data.attitude.yaw_deg = 90.0;
                reference_data.airspeed_valid = true;
                reference_data.altitude_valid = true;
                reference_data.gps_valid = true;
                reference_data.attitude_valid = true;

                auto result = validator.validateAtTestPoint(sensor_data, reference_data, test_point);
                test_results.push_back(result);
            }
        }
    }

    std::cout << "Completed " << test_results.size() << " test points\n\n";

    // Calculate coverage statistics
    auto stats = validator.calculateEnvelopeCoverage(test_results);

    std::cout << "Envelope Coverage Statistics:\n";
    std::cout << "  Total Test Points: " << stats.total_test_points << "\n";
    std::cout << "  Passed: " << stats.test_points_passed << "\n";
    std::cout << "  Failed: " << stats.test_points_failed << "\n";
    std::cout << "  Pass Rate: " << std::fixed << std::setprecision(2) << stats.pass_rate_percent << "%\n";
    std::cout << "  Envelope Coverage: " << std::fixed << std::setprecision(2) << stats.envelope_coverage_percent << "%\n\n";

    std::cout << "Section 3.4 Compliance: "
              << (stats.meets_section_3_4_criteria ? "YES" : "NO") << "\n\n";

    // Generate reports
    std::string cert_report = "/tmp/sensor_envelope_certification_report.txt";
    std::string hil_report = "/tmp/sensor_envelope_hil_report.txt";

    if (validator.generateCertificationReport(test_results, cert_report)) {
        std::cout << "Certification report generated: " << cert_report << "\n";
    }

    if (validator.generateHILTestReport(test_results, hil_report)) {
        std::cout << "HIL test report generated: " << hil_report << "\n";
    }

    std::cout << "\nWorst Case Errors:\n";
    std::cout << "  Max Airspeed Error: " << std::fixed << std::setprecision(2)
              << stats.max_airspeed_error_knots << " knots at "
              << stats.worst_case_airspeed_error_point.altitude_ft << " ft\n";
    std::cout << "  Max Altitude Error: " << std::fixed << std::setprecision(1)
              << stats.max_altitude_error_feet << " ft at "
              << stats.worst_case_altitude_error_point.altitude_ft << " ft\n";
}

int main() {
    std::cout << "Sensor Environmental Envelope Validation Examples\n";
    std::cout << "DO-178C Section 3.4 Compliance Demonstration\n";
    std::cout << std::string(60, '=') << "\n\n";

    try {
        example1_BasicTestPointValidation();
        example2_AltitudeRangeValidation();
        example3_TemperatureRangeValidation();
        example4_TurbulenceValidation();
        example5_IcingConditionValidation();
        example6_CertificationReport();

        std::cout << "\n" << std::string(60, '=') << "\n";
        std::cout << "All examples completed successfully!\n";
        std::cout << "Sensor accuracy validated across full operational envelope.\n";
        std::cout << std::string(60, '=') << "\n";

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}
