/**
 * @file magnetic_variation_converter_test.cpp
 * @brief Unit tests for Magnetic Variation Converter per PR-SIF-07
 *
 * DO-178C Performance Requirement Traceability:
 * - [PR-SIF-07]: System shall maintain heading estimation accuracy of +/- 1 degree
 *
 * Verification Requirement Traceability:
 * - [VR-SIF-03]: Acceptance testing shall verify fused attitude and airspeed remain within
 *                specified tolerances of reference instrumentation across the test flight envelope
 *
 * Related Requirements:
 * - [FR-SIF-08]: System shall provide fused state estimates including attitude and air data
 *
 * Test Coverage:
 * - True to magnetic heading conversion with explicit variation
 * - Magnetic to true heading conversion with explicit variation
 * - Heading wraparound handling at 0/360 degree boundary
 * - Conversion accuracy validation per PR-SIF-07 (+/- 1 degree)
 * - Magnetic variation interpolation from navigation waypoints
 * - Certification evidence generation for DO-178C compliance
 * - Error handling for invalid inputs
 */

#include "magnetic_variation_converter.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <cmath>
#include <vector>

namespace ap {
namespace test {

/**
 * @brief Test fixture for magnetic variation converter tests
 */
class MagneticVariationConverterTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create converter without navigation database for basic tests
        converter_ = std::make_unique<MagneticVariationConverter>();
        ASSERT_EQ(converter_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        converter_.reset();
    }

    /**
     * @brief Normalize heading to [0, 360) range
     */
    double normalizeHeading(double heading) {
        while (heading >= 360.0) heading -= 360.0;
        while (heading < 0.0) heading += 360.0;
        return heading;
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

    std::unique_ptr<MagneticVariationConverter> converter_;
};

// =============================================================================
// Test 1: PR-SIF-07 Accuracy Tolerance Verification
// =============================================================================

/**
 * @test Verify heading accuracy tolerance is correctly set per PR-SIF-07
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, AccuracyToleranceVerification) {
    EXPECT_DOUBLE_EQ(MagneticVariationConverter::HEADING_ACCURACY_TOLERANCE_DEGREES, 1.0)
        << "PR-SIF-07 requires heading accuracy tolerance of +/- 1 degree";
}

// =============================================================================
// Test 2: True to Magnetic Heading Conversion with Explicit Variation
// =============================================================================

/**
 * @test Verify true to magnetic heading conversion with east (positive) variation
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, TrueToMagneticEastVariation) {
    // East variation (positive): Magnetic heading is less than true heading
    // Example: True heading 090, East variation +10 -> Magnetic heading 080
    struct TestCase {
        double true_heading;
        double variation;
        double expected_magnetic;
    };

    std::vector<TestCase> test_cases = {
        {90.0, 10.0, 80.0},      // East variation, simple case
        {180.0, 15.0, 165.0},    // East variation, south heading
        {270.0, 5.0, 265.0},     // East variation, west heading
        {360.0, 12.0, 348.0},    // North heading (360)
        {0.0, 12.0, 348.0},      // North heading (0)
        {5.0, 10.0, 355.0},      // Crosses 360/0 boundary
    };

    for (const auto& tc : test_cases) {
        auto result = converter_->trueToMagnetic(tc.true_heading, tc.variation);
        EXPECT_TRUE(result.conversion_valid)
            << "Conversion should be valid for true=" << tc.true_heading
            << ", variation=" << tc.variation;
        EXPECT_NEAR(result.converted_heading, tc.expected_magnetic, 0.001)
            << "True " << tc.true_heading << " with variation " << tc.variation
            << " should give magnetic " << tc.expected_magnetic;
        EXPECT_DOUBLE_EQ(result.magnetic_variation, tc.variation);
    }
}

/**
 * @test Verify true to magnetic heading conversion with west (negative) variation
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, TrueToMagneticWestVariation) {
    // West variation (negative): Magnetic heading is more than true heading
    // Example: True heading 090, West variation -10 -> Magnetic heading 100
    struct TestCase {
        double true_heading;
        double variation;
        double expected_magnetic;
    };

    std::vector<TestCase> test_cases = {
        {90.0, -10.0, 100.0},     // West variation, simple case
        {180.0, -15.0, 195.0},    // West variation, south heading
        {270.0, -5.0, 275.0},     // West variation, west heading
        {350.0, -20.0, 10.0},     // Crosses 360/0 boundary
        {355.0, -10.0, 5.0},      // Crosses 360/0 boundary
    };

    for (const auto& tc : test_cases) {
        auto result = converter_->trueToMagnetic(tc.true_heading, tc.variation);
        EXPECT_TRUE(result.conversion_valid)
            << "Conversion should be valid for true=" << tc.true_heading
            << ", variation=" << tc.variation;
        EXPECT_NEAR(result.converted_heading, tc.expected_magnetic, 0.001)
            << "True " << tc.true_heading << " with variation " << tc.variation
            << " should give magnetic " << tc.expected_magnetic;
    }
}

// =============================================================================
// Test 3: Magnetic to True Heading Conversion with Explicit Variation
// =============================================================================

/**
 * @test Verify magnetic to true heading conversion with east (positive) variation
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, MagneticToTrueEastVariation) {
    // East variation (positive): True heading is more than magnetic heading
    // Example: Magnetic heading 080, East variation +10 -> True heading 090
    struct TestCase {
        double magnetic_heading;
        double variation;
        double expected_true;
    };

    std::vector<TestCase> test_cases = {
        {80.0, 10.0, 90.0},       // East variation, simple case
        {165.0, 15.0, 180.0},     // East variation, south heading
        {265.0, 5.0, 270.0},      // East variation, west heading
        {355.0, 10.0, 5.0},       // Crosses 360/0 boundary
        {350.0, 20.0, 10.0},      // Crosses 360/0 boundary
    };

    for (const auto& tc : test_cases) {
        auto result = converter_->magneticToTrue(tc.magnetic_heading, tc.variation);
        EXPECT_TRUE(result.conversion_valid)
            << "Conversion should be valid for magnetic=" << tc.magnetic_heading
            << ", variation=" << tc.variation;
        EXPECT_NEAR(result.converted_heading, tc.expected_true, 0.001)
            << "Magnetic " << tc.magnetic_heading << " with variation " << tc.variation
            << " should give true " << tc.expected_true;
    }
}

/**
 * @test Verify magnetic to true heading conversion with west (negative) variation
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, MagneticToTrueWestVariation) {
    // West variation (negative): True heading is less than magnetic heading
    // Example: Magnetic heading 100, West variation -10 -> True heading 090
    struct TestCase {
        double magnetic_heading;
        double variation;
        double expected_true;
    };

    std::vector<TestCase> test_cases = {
        {100.0, -10.0, 90.0},     // West variation, simple case
        {195.0, -15.0, 180.0},    // West variation, south heading
        {275.0, -5.0, 270.0},     // West variation, west heading
        {5.0, -10.0, 355.0},      // Crosses 360/0 boundary
        {10.0, -20.0, 350.0},     // Crosses 360/0 boundary
    };

    for (const auto& tc : test_cases) {
        auto result = converter_->magneticToTrue(tc.magnetic_heading, tc.variation);
        EXPECT_TRUE(result.conversion_valid)
            << "Conversion should be valid for magnetic=" << tc.magnetic_heading
            << ", variation=" << tc.variation;
        EXPECT_NEAR(result.converted_heading, tc.expected_true, 0.001)
            << "Magnetic " << tc.magnetic_heading << " with variation " << tc.variation
            << " should give true " << tc.expected_true;
    }
}

// =============================================================================
// Test 4: Bidirectional Conversion Consistency
// =============================================================================

/**
 * @test Verify that true -> magnetic -> true conversion returns original heading
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, BidirectionalConversionConsistency) {
    std::vector<double> test_headings = {0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0, 359.0};
    std::vector<double> test_variations = {-25.0, -15.0, -5.0, 0.0, 5.0, 15.0, 25.0};

    for (double true_heading : test_headings) {
        for (double variation : test_variations) {
            // Convert true to magnetic
            auto mag_result = converter_->trueToMagnetic(true_heading, variation);
            ASSERT_TRUE(mag_result.conversion_valid);

            // Convert magnetic back to true
            auto true_result = converter_->magneticToTrue(mag_result.converted_heading, variation);
            ASSERT_TRUE(true_result.conversion_valid);

            // Should recover original heading
            double error = calculateHeadingError(true_result.converted_heading, true_heading);
            EXPECT_LT(error, 0.001)
                << "Bidirectional conversion failed for true=" << true_heading
                << ", variation=" << variation
                << ", recovered=" << true_result.converted_heading;
        }
    }
}

// =============================================================================
// Test 5: Heading Normalization and Wraparound
// =============================================================================

/**
 * @test Verify heading normalization for out of range inputs
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, HeadingNormalization) {
    // Test out of range heading inputs
    struct TestCase {
        double input_heading;
        double variation;
        double expected_output;
    };

    std::vector<TestCase> test_cases = {
        {-10.0, 0.0, 350.0},      // Negative heading
        {370.0, 0.0, 10.0},       // Greater than 360
        {720.0, 0.0, 0.0},        // Multiple rotations
        {-370.0, 0.0, 350.0},     // Negative multiple rotations
        {450.0, 10.0, 80.0},      // Out of range with variation
    };

    for (const auto& tc : test_cases) {
        auto result = converter_->trueToMagnetic(tc.input_heading, tc.variation);
        EXPECT_TRUE(result.conversion_valid);
        EXPECT_NEAR(result.converted_heading, tc.expected_output, 0.001)
            << "Input " << tc.input_heading << " with variation " << tc.variation
            << " should normalize to " << tc.expected_output;
    }
}

// =============================================================================
// Test 6: Conversion Accuracy Validation per PR-SIF-07
// =============================================================================

/**
 * @test Validate heading conversion accuracy within +/- 1 degree tolerance
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, ConversionAccuracyValidation) {
    // Test cases within tolerance
    EXPECT_TRUE(converter_->validateConversionAccuracy(90.0, 90.0));
    EXPECT_TRUE(converter_->validateConversionAccuracy(90.0, 90.5));
    EXPECT_TRUE(converter_->validateConversionAccuracy(90.0, 89.5));
    EXPECT_TRUE(converter_->validateConversionAccuracy(90.0, 91.0));
    EXPECT_TRUE(converter_->validateConversionAccuracy(90.0, 89.0));

    // Test cases exceeding tolerance
    EXPECT_FALSE(converter_->validateConversionAccuracy(90.0, 91.5));
    EXPECT_FALSE(converter_->validateConversionAccuracy(90.0, 88.5));
    EXPECT_FALSE(converter_->validateConversionAccuracy(90.0, 92.0));

    // Test wraparound cases
    EXPECT_TRUE(converter_->validateConversionAccuracy(359.5, 0.5));
    EXPECT_TRUE(converter_->validateConversionAccuracy(0.5, 359.5));
    EXPECT_FALSE(converter_->validateConversionAccuracy(358.0, 1.0));
}

// =============================================================================
// Test 7: Invalid Variation Range Handling
// =============================================================================

/**
 * @test Verify rejection of invalid magnetic variation values
 */
TEST_F(MagneticVariationConverterTest, InvalidVariationRejection) {
    // Test invalid variation values
    auto result1 = converter_->trueToMagnetic(90.0, 200.0);  // > 180
    EXPECT_FALSE(result1.conversion_valid);
    EXPECT_FALSE(result1.error_message.empty());

    auto result2 = converter_->trueToMagnetic(90.0, -200.0); // < -180
    EXPECT_FALSE(result2.conversion_valid);
    EXPECT_FALSE(result2.error_message.empty());

    auto result3 = converter_->magneticToTrue(90.0, 181.0);
    EXPECT_FALSE(result3.conversion_valid);

    auto result4 = converter_->magneticToTrue(90.0, -181.0);
    EXPECT_FALSE(result4.conversion_valid);
}

// =============================================================================
// Test 8: Zero Variation Handling
// =============================================================================

/**
 * @test Verify handling of zero magnetic variation
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, ZeroVariationHandling) {
    std::vector<double> test_headings = {0.0, 45.0, 90.0, 180.0, 270.0, 359.0};

    for (double heading : test_headings) {
        // With zero variation, magnetic equals true
        auto mag_result = converter_->trueToMagnetic(heading, 0.0);
        EXPECT_TRUE(mag_result.conversion_valid);
        EXPECT_DOUBLE_EQ(mag_result.converted_heading, heading)
            << "Zero variation should not change heading";

        auto true_result = converter_->magneticToTrue(heading, 0.0);
        EXPECT_TRUE(true_result.conversion_valid);
        EXPECT_DOUBLE_EQ(true_result.converted_heading, heading)
            << "Zero variation should not change heading";
    }
}

// =============================================================================
// Test 9: Conversion Metrics Tracking
// =============================================================================

/**
 * @test Verify conversion metrics are correctly tracked for certification
 * @requirement [VR-SIF-03] Acceptance testing shall verify across test flight envelope
 */
TEST_F(MagneticVariationConverterTest, ConversionMetricsTracking) {
    // Reset metrics
    converter_->resetMetrics();

    auto initial_metrics = converter_->getConversionMetrics();
    EXPECT_EQ(initial_metrics.total_conversions, 0);
    EXPECT_EQ(initial_metrics.successful_conversions, 0);
    EXPECT_EQ(initial_metrics.failed_conversions, 0);

    // Perform successful conversions
    for (int i = 0; i < 10; i++) {
        auto result = converter_->trueToMagnetic(90.0 + i, 10.0);
        EXPECT_TRUE(result.conversion_valid);
    }

    auto metrics_after_success = converter_->getConversionMetrics();
    EXPECT_EQ(metrics_after_success.total_conversions, 10);
    EXPECT_EQ(metrics_after_success.successful_conversions, 10);
    EXPECT_EQ(metrics_after_success.failed_conversions, 0);

    // Perform failed conversion (invalid variation)
    auto failed_result = converter_->trueToMagnetic(90.0, 200.0);
    EXPECT_FALSE(failed_result.conversion_valid);

    auto metrics_after_failure = converter_->getConversionMetrics();
    EXPECT_EQ(metrics_after_failure.total_conversions, 11);
    EXPECT_EQ(metrics_after_failure.successful_conversions, 10);
    EXPECT_EQ(metrics_after_failure.failed_conversions, 1);
}

// =============================================================================
// Test 10: Certification Evidence Generation
// =============================================================================

/**
 * @test Verify certification evidence is properly generated for DO-178C compliance
 * @requirement [VR-SIF-03] Acceptance testing shall verify across test flight envelope
 */
TEST_F(MagneticVariationConverterTest, CertificationEvidenceGeneration) {
    // Reset and perform some conversions
    converter_->resetMetrics();

    for (int i = 0; i < 5; i++) {
        converter_->trueToMagnetic(90.0, 10.0);
    }

    auto evidence = converter_->generateCertificationEvidence();

    // Check required evidence fields
    EXPECT_EQ(evidence["requirement"], "PR-SIF-07");
    EXPECT_EQ(evidence["tolerance_degrees"], std::to_string(1.0));
    EXPECT_EQ(evidence["total_conversions"], "5");
    EXPECT_EQ(evidence["successful_conversions"], "5");
    EXPECT_EQ(evidence["failed_conversions"], "0");
    EXPECT_EQ(evidence["accuracy_compliance"], "PASS");

    // Verify navigation database status
    EXPECT_EQ(evidence["nav_database_available"], "NO");  // No nav db in this test
}

// =============================================================================
// Test 11: Navigation Database Availability Check
// =============================================================================

/**
 * @test Verify navigation database availability detection
 */
TEST_F(MagneticVariationConverterTest, NavigationDatabaseAvailability) {
    // Converter created without nav database
    EXPECT_FALSE(converter_->isNavigationDatabaseAvailable());

    // Conversion without nav database should fail when position based
    Position test_position;
    test_position.latitude_degrees = 40.0;
    test_position.longitude_degrees = -74.0;

    auto result = converter_->trueToMagnetic(90.0, test_position);
    EXPECT_FALSE(result.conversion_valid);
    EXPECT_FALSE(result.error_message.empty());
}

// =============================================================================
// Test 12: Cardinal Direction Conversions
// =============================================================================

/**
 * @test Verify conversion accuracy for all cardinal directions
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, CardinalDirectionConversions) {
    const double NYC_VARIATION = -13.0;  // Approximate west variation for NYC area

    struct CardinalTest {
        const char* direction;
        double true_heading;
        double expected_magnetic;
    };

    std::vector<CardinalTest> cardinal_tests = {
        {"North", 0.0, 13.0},
        {"East", 90.0, 103.0},
        {"South", 180.0, 193.0},
        {"West", 270.0, 283.0},
        {"Northeast", 45.0, 58.0},
        {"Southeast", 135.0, 148.0},
        {"Southwest", 225.0, 238.0},
        {"Northwest", 315.0, 328.0},
    };

    for (const auto& test : cardinal_tests) {
        auto result = converter_->trueToMagnetic(test.true_heading, NYC_VARIATION);
        EXPECT_TRUE(result.conversion_valid) << "Failed for " << test.direction;
        EXPECT_NEAR(result.converted_heading, test.expected_magnetic, 0.001)
            << "Cardinal direction " << test.direction
            << " conversion failed: expected " << test.expected_magnetic
            << " got " << result.converted_heading;
    }
}

// =============================================================================
// Test 13: Typical Flight Scenario Conversions
// =============================================================================

/**
 * @test Verify conversion for typical flight scenarios with known variations
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, TypicalFlightScenarios) {
    // Test common navigation scenarios

    // Runway 27 at airport with -10 degree west variation
    // True runway heading: 270, Magnetic runway heading: 280
    auto result1 = converter_->trueToMagnetic(270.0, -10.0);
    EXPECT_TRUE(result1.conversion_valid);
    EXPECT_NEAR(result1.converted_heading, 280.0, 0.001);

    // Flying outbound on a VOR radial of 045 magnetic, variation +5 east
    // Magnetic heading 045, True heading 040
    auto result2 = converter_->magneticToTrue(45.0, 5.0);
    EXPECT_TRUE(result2.conversion_valid);
    EXPECT_NEAR(result2.converted_heading, 50.0, 0.001);

    // Approach course 360 magnetic in area with -15 west variation
    // Magnetic 360, True 345
    auto result3 = converter_->magneticToTrue(360.0, -15.0);
    EXPECT_TRUE(result3.conversion_valid);
    EXPECT_NEAR(result3.converted_heading, 345.0, 0.001);
}

// =============================================================================
// Test 14: Extreme Variation Values
// =============================================================================

/**
 * @test Verify handling of extreme but valid magnetic variation values
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(MagneticVariationConverterTest, ExtremeVariationValues) {
    // Near magnetic poles, variation can be very large
    std::vector<double> extreme_variations = {-30.0, 30.0, -60.0, 60.0, -90.0, 90.0, -180.0, 180.0};

    for (double variation : extreme_variations) {
        auto result = converter_->trueToMagnetic(90.0, variation);
        EXPECT_TRUE(result.conversion_valid)
            << "Variation " << variation << " should be valid";

        double expected = normalizeHeading(90.0 - variation);
        EXPECT_NEAR(result.converted_heading, expected, 0.001)
            << "Extreme variation " << variation << " calculation incorrect";
    }
}

// =============================================================================
// Test 15: PR-SIF-07 Full Envelope Coverage
// =============================================================================

/**
 * @test Comprehensive test of heading conversion across full envelope
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [VR-SIF-03] Acceptance testing shall verify across test flight envelope
 */
TEST_F(MagneticVariationConverterTest, FullEnvelopeCoverage) {
    const int HEADING_STEPS = 36;    // Every 10 degrees
    const int VARIATION_STEPS = 12;  // Every 5 degrees from -30 to +30

    int total_tests = 0;
    int passed_tests = 0;

    for (int h = 0; h < HEADING_STEPS; h++) {
        double true_heading = h * 10.0;

        for (int v = 0; v < VARIATION_STEPS; v++) {
            double variation = -30.0 + v * 5.0;

            // True to magnetic
            auto mag_result = converter_->trueToMagnetic(true_heading, variation);

            // Magnetic back to true
            auto true_result = converter_->magneticToTrue(mag_result.converted_heading, variation);

            total_tests++;

            if (mag_result.conversion_valid && true_result.conversion_valid) {
                double error = calculateHeadingError(true_result.converted_heading, true_heading);
                if (error < 0.001) {
                    passed_tests++;
                }
            }
        }
    }

    // All bidirectional conversions should pass
    EXPECT_EQ(passed_tests, total_tests)
        << "Full envelope coverage: " << passed_tests << "/" << total_tests << " passed";

    // Verify metrics show high success rate
    auto metrics = converter_->getConversionMetrics();
    double success_rate = static_cast<double>(metrics.successful_conversions) /
                          static_cast<double>(metrics.total_conversions);
    EXPECT_GT(success_rate, 0.99)
        << "Success rate should be > 99%, got " << (success_rate * 100) << "%";

    std::cout << "Full envelope coverage test:" << std::endl;
    std::cout << "  Total tests: " << total_tests << std::endl;
    std::cout << "  Passed: " << passed_tests << std::endl;
    std::cout << "  Success rate: " << (success_rate * 100) << "%" << std::endl;
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
