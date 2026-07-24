/**
 * @file test_floating_point_precision.cpp
 * @brief Unit tests for floating point precision enforcement per PR-FCC-06
 *
 * These tests verify compile time and runtime enforcement of the 32-bit
 * minimum floating point precision requirement for control law computations.
 *
 * Requirements Coverage:
 *   PR-FCC-06: 32-bit floating point precision enforcement
 *   PR-FCC-07: Actuator command resolution of at least 0.1 degrees
 *   VR-FCC-02: Structural coverage analysis per DO-178C DAL A/B
 */

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "floating_point_precision.h"
#include "ap_types.h"
#include "control_laws.h"

namespace ap {
namespace precision {
namespace test {

class FloatingPointPrecisionTest : public ::testing::Test {
protected:
    void SetUp() override {
    }

    void TearDown() override {
    }
};

/**
 * @test Verify float type meets IEEE 754 single precision requirements
 *
 * PR-FCC-06: The system shall execute control law computations with a
 * minimum precision of 32-bit floating point.
 */
TEST_F(FloatingPointPrecisionTest, FloatTypeMeetsIEEE754SinglePrecision) {
    EXPECT_GE(sizeof(float), 4u) << "float must be at least 4 bytes";
    EXPECT_GE(std::numeric_limits<float>::digits, IEEE754_SINGLE_MANTISSA_BITS)
        << "float must have at least 23 mantissa bits";
    EXPECT_TRUE(std::numeric_limits<float>::is_iec559)
        << "float must conform to IEEE 754";
}

/**
 * @test Verify double type meets IEEE 754 double precision requirements
 *
 * The control law implementation uses double precision which exceeds
 * the PR-FCC-06 minimum requirement.
 */
TEST_F(FloatingPointPrecisionTest, DoubleTypeMeetsIEEE754DoublePrecision) {
    EXPECT_GE(sizeof(double), 8u) << "double must be at least 8 bytes";
    EXPECT_GE(std::numeric_limits<double>::digits, IEEE754_DOUBLE_MANTISSA_BITS)
        << "double must have at least 52 mantissa bits";
    EXPECT_TRUE(std::numeric_limits<double>::is_iec559)
        << "double must conform to IEEE 754";
}

/**
 * @test Verify ControlLawFloat type alias meets precision requirements
 *
 * PR-FCC-06: Verify the dedicated control law computation type meets
 * minimum precision requirements.
 */
TEST_F(FloatingPointPrecisionTest, ControlLawFloatMeetsPrecisionRequirements) {
    EXPECT_GE(sizeof(ControlLawFloat), MINIMUM_CONTROL_LAW_TYPE_SIZE_BYTES)
        << "ControlLawFloat must be at least 4 bytes";
    EXPECT_GE(std::numeric_limits<ControlLawFloat>::digits, MINIMUM_CONTROL_LAW_PRECISION_BITS)
        << "ControlLawFloat must have at least 23 mantissa bits";
}

/**
 * @test Verify type trait correctly identifies precision compliant types
 */
TEST_F(FloatingPointPrecisionTest, IsPrecisionCompliantTraitWorks) {
    EXPECT_TRUE(is_precision_compliant_v<float>);
    EXPECT_TRUE(is_precision_compliant_v<double>);
    EXPECT_TRUE(is_precision_compliant_v<long double>);
    EXPECT_TRUE(is_precision_compliant_v<ControlLawFloat>);

    EXPECT_FALSE(is_precision_compliant_v<int>);
    EXPECT_FALSE(is_precision_compliant_v<uint32_t>);
    EXPECT_FALSE(is_precision_compliant_v<int64_t>);
}

/**
 * @test Verify command resolution can distinguish 0.1 degree increments
 *
 * PR-FCC-07: The system shall maintain actuator command resolution of
 * at least 0.1 degrees of control surface deflection.
 */
TEST_F(FloatingPointPrecisionTest, CommandResolutionMeetsRequirement) {
    const double command1 = 10.0;
    const double command2 = 10.0 + MINIMUM_COMMAND_RESOLUTION_DEG;

    EXPECT_NE(command1, command2)
        << "Must distinguish commands differing by 0.1 degrees";

    const double half_resolution = MINIMUM_COMMAND_RESOLUTION_DEG / 2.0;
    const double command3 = 10.0 + half_resolution;

    EXPECT_NE(command1, command3)
        << "Must distinguish commands differing by 0.05 degrees";
}

/**
 * @test Verify epsilon is small enough for required precision
 *
 * Ensures the machine epsilon is sufficiently small to represent
 * control commands at the required resolution.
 */
TEST_F(FloatingPointPrecisionTest, EpsilonSufficientForControlPrecision) {
    EXPECT_LT(std::numeric_limits<double>::epsilon(), MINIMUM_COMMAND_RESOLUTION_DEG / 1000.0)
        << "epsilon must be small enough for 0.1 degree resolution";

    const double max_deflection = 25.0;
    const double required_precision = MINIMUM_COMMAND_RESOLUTION_DEG;

    double test_value = max_deflection;
    double test_increment = test_value + required_precision;

    EXPECT_GT(test_increment - test_value, required_precision / 2.0)
        << "Precision loss at maximum deflection angle";
}

/**
 * @test Verify precision is maintained across control law computation range
 *
 * Tests that the required precision is maintained throughout the typical
 * control surface deflection range of +/- 25 degrees.
 */
TEST_F(FloatingPointPrecisionTest, PrecisionMaintainedAcrossControlRange) {
    const double min_deflection = -25.0;
    const double max_deflection = 25.0;
    const double resolution = MINIMUM_COMMAND_RESOLUTION_DEG;

    for (double angle = min_deflection; angle <= max_deflection; angle += 1.0) {
        double value = angle;
        double incremented = value + resolution;

        EXPECT_NE(value, incremented)
            << "Lost precision at deflection angle: " << angle << " degrees";

        double difference = incremented - value;
        EXPECT_NEAR(difference, resolution, resolution * 0.001)
            << "Precision error at deflection angle: " << angle << " degrees";
    }
}

/**
 * @test Verify verify_precision template function works correctly
 */
TEST_F(FloatingPointPrecisionTest, VerifyPrecisionTemplateFunction) {
    EXPECT_TRUE(verify_precision<double>());
    EXPECT_TRUE(verify_precision<float>());
    EXPECT_TRUE(verify_precision<ControlLawFloat>());
}

/**
 * @test Verify ap_types.h includes precision enforcement
 *
 * The Degrees, Radians, and other unit types in ap_types.h should
 * use precision compliant types for control law computations.
 */
TEST_F(FloatingPointPrecisionTest, ApTypesMeetPrecisionRequirements) {
    EXPECT_TRUE(is_precision_compliant_v<Degrees>);
    EXPECT_TRUE(is_precision_compliant_v<Radians>);
    EXPECT_TRUE(is_precision_compliant_v<Knots>);
    EXPECT_TRUE(is_precision_compliant_v<Feet>);
    EXPECT_TRUE(is_precision_compliant_v<DegreesPerSecond>);
    EXPECT_TRUE(is_precision_compliant_v<RadiansPerSecond>);
}

/**
 * @test Verify precision constants are correctly defined
 */
TEST_F(FloatingPointPrecisionTest, PrecisionConstantsCorrectlyDefined) {
    EXPECT_EQ(IEEE754_SINGLE_MANTISSA_BITS, 23);
    EXPECT_EQ(IEEE754_SINGLE_TOTAL_BITS, 32);
    EXPECT_EQ(IEEE754_DOUBLE_MANTISSA_BITS, 52);
    EXPECT_EQ(IEEE754_DOUBLE_TOTAL_BITS, 64);
    EXPECT_EQ(MINIMUM_CONTROL_LAW_PRECISION_BITS, 23);
    EXPECT_EQ(MINIMUM_CONTROL_LAW_TYPE_SIZE_BYTES, 4);
    EXPECT_DOUBLE_EQ(MINIMUM_COMMAND_RESOLUTION_DEG, 0.1);
}

} // namespace test
} // namespace precision
} // namespace ap
