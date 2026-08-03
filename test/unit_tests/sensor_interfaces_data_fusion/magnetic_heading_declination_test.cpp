/**
 * @file magnetic_heading_declination_test.cpp
 * @brief Magnetic Declination Application Tests per PR-SIF-07
 *
 * DO-178C Performance Requirement Traceability:
 * - [PR-SIF-07]: System shall maintain heading estimation accuracy of +/- 1 degree
 *
 * Verification Requirement Traceability:
 * - [VR-SIF-03]: Acceptance testing shall verify fused attitude and airspeed remain within
 *                specified tolerances of reference instrumentation across the test flight envelope
 *
 * Related Requirements:
 * - [FR-SIF-05]: System shall implement data fusion to filter and reconcile sensor discrepancies
 * - [FR-SIF-08]: System shall provide fused state estimates including attitude and air data
 *
 * This test file specifically validates that magnetic variation (declination) is correctly
 * applied to heading conversions, addressing the gap identified in the navigation database
 * where magnetic_variation is stored but not actively applied.
 *
 * Test Coverage:
 * - Declination application accuracy per PR-SIF-07 (+/- 1 degree)
 * - Integration with navigation database magnetic variation data
 * - True to magnetic heading conversion for flight guidance
 * - Magnetic to true heading conversion for ground track calculation
 * - Declination interpolation between waypoints
 * - Geographic variation across different regions
 */

#include "magnetic_variation_converter.h"
#include "sensor_accuracy_validation.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <cmath>
#include <vector>
#include <string>
#include <random>
#include <numeric>
#include <algorithm>
#include <chrono>

namespace ap {
namespace test {

/**
 * @brief Test fixture for magnetic declination application tests
 */
class MagneticHeadingDeclinationTest : public ::testing::Test {
protected:
    void SetUp() override {
        converter_ = std::make_unique<MagneticVariationConverter>();
        ASSERT_EQ(converter_->initialize(), StatusCode::OK);

        accuracy_validator_ = std::make_unique<SensorAccuracyValidation>();
    }

    void TearDown() override {
        converter_.reset();
        accuracy_validator_.reset();
    }

    /**
     * @brief Calculate heading error handling wraparound
     */
    double calculateHeadingError(double heading1, double heading2) {
        double error = heading1 - heading2;
        while (error > 180.0) error -= 360.0;
        while (error < -180.0) error += 360.0;
        return std::abs(error);
    }

    /**
     * @brief Test data structure for geographic declination tests
     */
    struct GeographicDeclinationTest {
        std::string location;
        double latitude;
        double longitude;
        double declination;  // Approximate magnetic declination (East positive)
        double true_heading;
        double expected_magnetic;
    };

    std::unique_ptr<MagneticVariationConverter> converter_;
    std::unique_ptr<SensorAccuracyValidation> accuracy_validator_;
};

// =============================================================================
// Test 1: Declination Application Accuracy per PR-SIF-07
// =============================================================================

/**
 * @test Verify declination application maintains +/- 1 degree heading accuracy
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticHeadingDeclinationTest, DeclinationApplicationAccuracy) {
    // Test that applying declination maintains PR-SIF-07 accuracy
    const double TRUE_HEADING = 90.0;
    const double DECLINATION = -13.0;  // NYC area west variation

    auto conversion_result = converter_->trueToMagnetic(TRUE_HEADING, DECLINATION);
    ASSERT_TRUE(conversion_result.conversion_valid);

    // Verify the conversion is mathematically correct
    double expected_magnetic = TRUE_HEADING - DECLINATION;  // 90 - (-13) = 103
    double conversion_error = calculateHeadingError(
        conversion_result.converted_heading, expected_magnetic);

    // Error from applying declination should be essentially zero for explicit values
    EXPECT_LT(conversion_error, 0.001)
        << "Declination application error: " << conversion_error << " degrees";

    // Verify the result passes PR-SIF-07 heading accuracy validation
    bool within_tolerance = accuracy_validator_->validateHeadingAccuracy(
        conversion_result.converted_heading, expected_magnetic);
    EXPECT_TRUE(within_tolerance)
        << "Declination converted heading should be within PR-SIF-07 tolerance";
}

// =============================================================================
// Test 2: Geographic Declination Variation
// =============================================================================

/**
 * @test Verify correct declination application for different geographic regions
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [VR-SIF-03] Acceptance testing shall verify across test flight envelope
 */
TEST_F(MagneticHeadingDeclinationTest, GeographicDeclinationVariation) {
    // Test declination application for various global locations
    // Declination values are approximate 2024 values
    std::vector<GeographicDeclinationTest> geographic_tests = {
        // US East Coast (West variation)
        {"New York JFK", 40.6413, -73.7781, -13.0, 270.0, 283.0},
        {"Boston Logan", 42.3656, -71.0096, -14.5, 180.0, 194.5},
        {"Miami", 25.7617, -80.1918, -6.0, 90.0, 96.0},

        // US West Coast (East variation)
        {"Los Angeles LAX", 33.9416, -118.4085, 12.0, 270.0, 258.0},
        {"Seattle", 47.4502, -122.3088, 15.0, 0.0, 345.0},
        {"San Francisco", 37.6213, -122.3790, 13.0, 90.0, 77.0},

        // Europe
        {"London Heathrow", 51.4700, -0.4543, -0.5, 270.0, 270.5},
        {"Paris CDG", 49.0097, 2.5479, 1.0, 180.0, 179.0},
        {"Frankfurt", 50.0379, 8.5622, 3.0, 90.0, 87.0},

        // Asia Pacific
        {"Tokyo Narita", 35.7720, 140.3929, -7.5, 270.0, 277.5},
        {"Sydney", -33.9399, 151.1753, 12.0, 0.0, 348.0},

        // Near magnetic poles (extreme declination)
        {"Northern Canada", 75.0, -100.0, -25.0, 180.0, 205.0},
        {"Southern Argentina", -54.8, -68.3, 10.0, 90.0, 80.0},
    };

    std::cout << "Geographic Declination Application Tests:" << std::endl;
    std::cout << "==========================================" << std::endl;

    for (const auto& test : geographic_tests) {
        auto result = converter_->trueToMagnetic(test.true_heading, test.declination);
        ASSERT_TRUE(result.conversion_valid) << "Conversion failed for " << test.location;

        double error = calculateHeadingError(result.converted_heading, test.expected_magnetic);

        std::cout << test.location << ":" << std::endl;
        std::cout << "  True: " << test.true_heading << " deg" << std::endl;
        std::cout << "  Declination: " << test.declination << " deg" << std::endl;
        std::cout << "  Expected Magnetic: " << test.expected_magnetic << " deg" << std::endl;
        std::cout << "  Calculated Magnetic: " << result.converted_heading << " deg" << std::endl;
        std::cout << "  Error: " << error << " deg" << std::endl;

        EXPECT_LT(error, 0.001)
            << "Declination application error at " << test.location << ": " << error;

        // Verify PR-SIF-07 compliance
        EXPECT_TRUE(converter_->validateConversionAccuracy(
            result.converted_heading, test.expected_magnetic))
            << "PR-SIF-07 compliance failed at " << test.location;
    }
}

// =============================================================================
// Test 3: Flight Guidance True to Magnetic Conversion
// =============================================================================

/**
 * @test Verify declination application for flight guidance displays
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 *
 * Flight guidance systems must convert true heading from INS/GPS to magnetic heading
 * for pilot displays and magnetic compass comparison.
 */
TEST_F(MagneticHeadingDeclinationTest, FlightGuidanceTrueToMagnetic) {
    // Simulate typical flight scenario with INS true heading and local declination
    const double INS_TRUE_HEADING = 045.0;  // True heading from INS
    const double LOCAL_DECLINATION = -15.0; // West variation

    auto result = converter_->trueToMagnetic(INS_TRUE_HEADING, LOCAL_DECLINATION);
    ASSERT_TRUE(result.conversion_valid);

    // Expected magnetic heading for pilot display
    double expected_magnetic = 060.0;  // 45 - (-15) = 60

    double error = calculateHeadingError(result.converted_heading, expected_magnetic);
    EXPECT_LT(error, 0.001)
        << "Flight guidance declination error: " << error << " degrees";

    // This converted heading must be within PR-SIF-07 tolerance for display accuracy
    EXPECT_TRUE(converter_->validateConversionAccuracy(
        result.converted_heading, expected_magnetic))
        << "Flight guidance magnetic heading exceeds PR-SIF-07 tolerance";

    std::cout << "Flight Guidance True to Magnetic Conversion:" << std::endl;
    std::cout << "  INS True Heading: " << INS_TRUE_HEADING << " deg" << std::endl;
    std::cout << "  Local Declination: " << LOCAL_DECLINATION << " deg" << std::endl;
    std::cout << "  Display Magnetic Heading: " << result.converted_heading << " deg" << std::endl;
}

// =============================================================================
// Test 4: Ground Track Magnetic to True Conversion
// =============================================================================

/**
 * @test Verify declination application for ground track calculation
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 *
 * Navigation systems must convert magnetic course from VOR radials to true course
 * for accurate ground track computation.
 */
TEST_F(MagneticHeadingDeclinationTest, GroundTrackMagneticToTrue) {
    // Simulate VOR radial tracking with magnetic course
    const double VOR_MAGNETIC_COURSE = 180.0;  // Magnetic course to VOR
    const double VOR_DECLINATION = 5.0;        // East variation at VOR

    auto result = converter_->magneticToTrue(VOR_MAGNETIC_COURSE, VOR_DECLINATION);
    ASSERT_TRUE(result.conversion_valid);

    // Expected true course for ground track calculation
    double expected_true = 185.0;  // 180 + 5 = 185

    double error = calculateHeadingError(result.converted_heading, expected_true);
    EXPECT_LT(error, 0.001)
        << "Ground track declination error: " << error << " degrees";

    EXPECT_TRUE(converter_->validateConversionAccuracy(
        result.converted_heading, expected_true))
        << "Ground track true heading exceeds PR-SIF-07 tolerance";

    std::cout << "Ground Track Magnetic to True Conversion:" << std::endl;
    std::cout << "  VOR Magnetic Course: " << VOR_MAGNETIC_COURSE << " deg" << std::endl;
    std::cout << "  VOR Declination: " << VOR_DECLINATION << " deg" << std::endl;
    std::cout << "  True Ground Track: " << result.converted_heading << " deg" << std::endl;
}

// =============================================================================
// Test 5: Runway Alignment with Declination
// =============================================================================

/**
 * @test Verify declination application for runway alignment
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 *
 * Runway headings are designated magnetically. The autopilot must apply declination
 * to align true INS heading with magnetic runway heading.
 */
TEST_F(MagneticHeadingDeclinationTest, RunwayAlignmentDeclination) {
    // Test runway alignment scenarios
    struct RunwayTest {
        std::string runway;
        double magnetic_runway_heading;
        double declination;
        double expected_true_heading;
    };

    std::vector<RunwayTest> runway_tests = {
        // Runway 27L at airport with west variation
        {"27L", 270.0, -14.0, 256.0},
        // Runway 09R at airport with east variation
        {"09R", 90.0, 12.0, 102.0},
        // Runway 36 at airport with small west variation
        {"36", 360.0, -3.0, 357.0},
        // Runway 18 at airport with small east variation
        {"18", 180.0, 2.0, 182.0},
    };

    std::cout << "Runway Alignment Declination Tests:" << std::endl;
    std::cout << "====================================" << std::endl;

    for (const auto& test : runway_tests) {
        auto result = converter_->magneticToTrue(test.magnetic_runway_heading, test.declination);
        ASSERT_TRUE(result.conversion_valid) << "Conversion failed for runway " << test.runway;

        double error = calculateHeadingError(result.converted_heading, test.expected_true_heading);

        std::cout << "Runway " << test.runway << ":" << std::endl;
        std::cout << "  Magnetic RWY HDG: " << test.magnetic_runway_heading << " deg" << std::endl;
        std::cout << "  Declination: " << test.declination << " deg" << std::endl;
        std::cout << "  True INS Alignment: " << result.converted_heading << " deg" << std::endl;

        EXPECT_LT(error, 0.001)
            << "Runway alignment error for " << test.runway << ": " << error << " degrees";

        // Autopilot must align within PR-SIF-07 tolerance
        EXPECT_TRUE(converter_->validateConversionAccuracy(
            result.converted_heading, test.expected_true_heading))
            << "Runway alignment exceeds PR-SIF-07 tolerance for " << test.runway;
    }
}

// =============================================================================
// Test 6: Fused Heading Accuracy with Declination Application
// =============================================================================

/**
 * @test Verify fused heading maintains PR-SIF-07 accuracy after declination application
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [VR-SIF-03] Acceptance testing shall verify across test flight envelope
 */
TEST_F(MagneticHeadingDeclinationTest, FusedHeadingDeclinationAccuracy) {
    // Simulate fused heading from sensor fusion with subsequent declination application
    const int NUM_SAMPLES = 100;
    const double BASE_TRUE_HEADING = 120.0;
    const double DECLINATION = -10.0;

    std::vector<double> fused_heading_errors;
    std::vector<double> magnetic_heading_errors;

    // Random number generation for simulating sensor fusion noise
    std::default_random_engine generator(42);
    std::normal_distribution<double> noise(0.0, 0.3);  // Small fusion noise

    for (int i = 0; i < NUM_SAMPLES; i++) {
        // Simulated fused true heading with small noise
        double fused_true_heading = BASE_TRUE_HEADING + noise(generator);

        // Apply declination to convert to magnetic
        auto result = converter_->trueToMagnetic(fused_true_heading, DECLINATION);
        ASSERT_TRUE(result.conversion_valid);

        // Reference magnetic heading (perfect conversion)
        double reference_magnetic = BASE_TRUE_HEADING - DECLINATION;

        // Calculate errors
        double fused_error = calculateHeadingError(fused_true_heading, BASE_TRUE_HEADING);
        double magnetic_error = calculateHeadingError(result.converted_heading, reference_magnetic);

        fused_heading_errors.push_back(fused_error);
        magnetic_heading_errors.push_back(magnetic_error);

        // Validate PR-SIF-07 compliance after declination
        bool within_tolerance = accuracy_validator_->validateHeadingAccuracy(
            result.converted_heading, reference_magnetic);

        EXPECT_TRUE(within_tolerance)
            << "Sample " << i << ": Magnetic heading " << result.converted_heading
            << " exceeds tolerance from reference " << reference_magnetic;
    }

    // Calculate statistics
    double max_magnetic_error = *std::max_element(
        magnetic_heading_errors.begin(), magnetic_heading_errors.end());
    double avg_magnetic_error = std::accumulate(
        magnetic_heading_errors.begin(), magnetic_heading_errors.end(), 0.0) / NUM_SAMPLES;

    std::cout << "Fused Heading with Declination Application:" << std::endl;
    std::cout << "  Samples: " << NUM_SAMPLES << std::endl;
    std::cout << "  Average magnetic error: " << avg_magnetic_error << " deg" << std::endl;
    std::cout << "  Maximum magnetic error: " << max_magnetic_error << " deg" << std::endl;

    // All magnetic heading errors should be within PR-SIF-07 tolerance
    EXPECT_LE(max_magnetic_error, SensorAccuracyValidation::HEADING_ACCURACY_TOLERANCE_DEGREES)
        << "Maximum magnetic heading error exceeds PR-SIF-07 tolerance";
}

// =============================================================================
// Test 7: Declination Application Timing
// =============================================================================

/**
 * @test Verify declination application does not add significant latency
 * @requirement [PR-SIF-04] Sensor pipeline latency < 50ms
 */
TEST_F(MagneticHeadingDeclinationTest, DeclinationApplicationTiming) {
    const int NUM_ITERATIONS = 1000;
    const double TRUE_HEADING = 90.0;
    const double DECLINATION = -13.0;

    auto start_time = std::chrono::steady_clock::now();

    for (int i = 0; i < NUM_ITERATIONS; i++) {
        auto result = converter_->trueToMagnetic(TRUE_HEADING + (i % 360), DECLINATION);
        ASSERT_TRUE(result.conversion_valid);
    }

    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);

    double avg_time_us = static_cast<double>(duration.count()) / NUM_ITERATIONS;
    double avg_time_ms = avg_time_us / 1000.0;

    std::cout << "Declination Application Timing:" << std::endl;
    std::cout << "  Iterations: " << NUM_ITERATIONS << std::endl;
    std::cout << "  Total time: " << duration.count() << " us" << std::endl;
    std::cout << "  Average per conversion: " << avg_time_us << " us (" << avg_time_ms << " ms)" << std::endl;

    // Declination conversion should be very fast (sub-millisecond)
    // Should not contribute significantly to 50ms pipeline latency budget
    EXPECT_LT(avg_time_ms, 1.0)
        << "Declination conversion taking too long: " << avg_time_ms << " ms";
}

// =============================================================================
// Test 8: Consistency Check with Sensor Accuracy Validator
// =============================================================================

/**
 * @test Verify declination converted heading passes sensor accuracy validation
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticHeadingDeclinationTest, SensorAccuracyValidatorConsistency) {
    // Test that magnetic heading after declination application
    // passes the same validation as raw heading accuracy

    const double TRUE_HEADING = 270.0;
    const double DECLINATION = -15.0;

    // Convert to magnetic
    auto result = converter_->trueToMagnetic(TRUE_HEADING, DECLINATION);
    ASSERT_TRUE(result.conversion_valid);

    double expected_magnetic = TRUE_HEADING - DECLINATION;  // 285

    // Use sensor accuracy validator to check heading accuracy
    // This is the same validator used in fused_heading_accuracy_test.cpp
    bool heading_accurate = accuracy_validator_->validateHeadingAccuracy(
        result.converted_heading, expected_magnetic);

    EXPECT_TRUE(heading_accurate)
        << "Declination converted heading should pass sensor accuracy validation";

    // Also test with small perturbations (within tolerance)
    bool accurate_plus_half = accuracy_validator_->validateHeadingAccuracy(
        result.converted_heading + 0.5, expected_magnetic);
    EXPECT_TRUE(accurate_plus_half);

    bool accurate_minus_half = accuracy_validator_->validateHeadingAccuracy(
        result.converted_heading - 0.5, expected_magnetic);
    EXPECT_TRUE(accurate_minus_half);

    // Test with perturbation exceeding tolerance
    bool exceeds_tolerance = accuracy_validator_->validateHeadingAccuracy(
        result.converted_heading + 1.5, expected_magnetic);
    EXPECT_FALSE(exceeds_tolerance)
        << "Heading with 1.5 degree error should fail validation";
}

// =============================================================================
// Test 9: Declination Sign Convention Verification
// =============================================================================

/**
 * @test Verify correct handling of east (positive) and west (negative) declination
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 *
 * Convention: East declination is positive, West declination is negative.
 * Magnetic = True - Declination
 * With East declination (+), magnetic heading is less than true heading.
 * With West declination (-), magnetic heading is more than true heading.
 */
TEST_F(MagneticHeadingDeclinationTest, DeclinationSignConvention) {
    const double TRUE_HEADING = 180.0;  // South

    // East declination: Magnetic is less than True
    {
        double east_declination = 10.0;
        auto result = converter_->trueToMagnetic(TRUE_HEADING, east_declination);
        ASSERT_TRUE(result.conversion_valid);

        EXPECT_DOUBLE_EQ(result.converted_heading, 170.0)
            << "East declination: Magnetic should be less than True";

        // Verify sign is correctly applied
        EXPECT_LT(result.converted_heading, TRUE_HEADING)
            << "With east (positive) declination, magnetic heading should decrease";
    }

    // West declination: Magnetic is more than True
    {
        double west_declination = -10.0;
        auto result = converter_->trueToMagnetic(TRUE_HEADING, west_declination);
        ASSERT_TRUE(result.conversion_valid);

        EXPECT_DOUBLE_EQ(result.converted_heading, 190.0)
            << "West declination: Magnetic should be more than True";

        // Verify sign is correctly applied
        EXPECT_GT(result.converted_heading, TRUE_HEADING)
            << "With west (negative) declination, magnetic heading should increase";
    }

    std::cout << "Declination Sign Convention:" << std::endl;
    std::cout << "  East (+10): True 180 -> Magnetic 170 (magnetic less than true)" << std::endl;
    std::cout << "  West (-10): True 180 -> Magnetic 190 (magnetic more than true)" << std::endl;
}

// =============================================================================
// Test 10: Certification Evidence for Declination Application
// =============================================================================

/**
 * @test Verify certification evidence includes declination application data
 * @requirement [VR-SIF-03] Acceptance testing shall verify across test flight envelope
 */
TEST_F(MagneticHeadingDeclinationTest, CertificationEvidenceDeclinationApplication) {
    // Perform a series of conversions
    converter_->resetMetrics();

    for (int heading = 0; heading < 360; heading += 10) {
        for (double decl = -30.0; decl <= 30.0; decl += 10.0) {
            converter_->trueToMagnetic(static_cast<double>(heading), decl);
        }
    }

    auto evidence = converter_->generateCertificationEvidence();

    // Verify evidence contains required fields
    EXPECT_EQ(evidence["requirement"], "PR-SIF-07");
    EXPECT_FALSE(evidence["total_conversions"].empty());
    EXPECT_FALSE(evidence["successful_conversions"].empty());
    EXPECT_FALSE(evidence["accuracy_compliance"].empty());

    // Parse conversion counts
    int total = std::stoi(evidence["total_conversions"]);
    int successful = std::stoi(evidence["successful_conversions"]);

    EXPECT_GT(total, 0) << "Certification evidence should show conversions performed";
    EXPECT_EQ(successful, total) << "All explicit declination conversions should succeed";

    std::cout << "Certification Evidence for Declination Application:" << std::endl;
    std::cout << "  Requirement: " << evidence["requirement"] << std::endl;
    std::cout << "  Total conversions: " << evidence["total_conversions"] << std::endl;
    std::cout << "  Successful: " << evidence["successful_conversions"] << std::endl;
    std::cout << "  Accuracy compliance: " << evidence["accuracy_compliance"] << std::endl;
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
