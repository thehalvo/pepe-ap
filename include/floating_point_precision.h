#ifndef FLOATING_POINT_PRECISION_H
#define FLOATING_POINT_PRECISION_H

/**
 * @file floating_point_precision.h
 * @brief Compile time floating point precision enforcement for DO-178C compliance
 *
 * This header enforces minimum floating point precision at compile time per
 * PR-FCC-06: The system shall execute control law computations with a minimum
 * precision of 32-bit floating point.
 *
 * Requirements Coverage:
 *   PR-FCC-06: 32-bit floating point precision enforcement
 *   PR-FCC-07: Actuator command resolution of at least 0.1 degrees
 *   CR-SW-01: DAL A MC/DC coverage structural compliance
 *
 * The implementation uses 64-bit double precision which exceeds the minimum
 * requirement. These static assertions prevent accidental precision reduction
 * during code changes or platform porting.
 */

#include <cstdint>
#include <limits>
#include <type_traits>

namespace ap {
namespace precision {

/**
 * IEEE 754 precision constants for verification
 */
constexpr int IEEE754_SINGLE_MANTISSA_BITS = 23;
constexpr int IEEE754_SINGLE_TOTAL_BITS = 32;
constexpr int IEEE754_DOUBLE_MANTISSA_BITS = 52;
constexpr int IEEE754_DOUBLE_TOTAL_BITS = 64;

/**
 * Minimum precision requirements per PR-FCC-06
 */
constexpr int MINIMUM_CONTROL_LAW_PRECISION_BITS = IEEE754_SINGLE_MANTISSA_BITS;
constexpr int MINIMUM_CONTROL_LAW_TYPE_SIZE_BYTES = 4;

/**
 * PR-FCC-07: Command resolution requirement of 0.1 degrees
 * This value must be representable with the chosen precision
 */
constexpr double MINIMUM_COMMAND_RESOLUTION_DEG = 0.1;

/**
 * @brief Static assertions for float type compliance
 *
 * Enforces IEEE 754 single precision (32-bit) as minimum for float type.
 * While the codebase uses double, float may be used for intermediate
 * calculations or sensor interfaces.
 */
static_assert(sizeof(float) >= 4,
    "PR-FCC-06 violation: float type must be at least 32 bits (4 bytes)");

static_assert(std::numeric_limits<float>::digits >= IEEE754_SINGLE_MANTISSA_BITS,
    "PR-FCC-06 violation: float type must have at least 23 mantissa bits");

static_assert(std::numeric_limits<float>::is_iec559,
    "PR-FCC-06 violation: float type must conform to IEEE 754");

/**
 * @brief Static assertions for double type compliance
 *
 * The autopilot control laws use double precision (64-bit) which exceeds
 * the PR-FCC-06 minimum requirement. These assertions ensure the platform
 * provides proper double precision support.
 */
static_assert(sizeof(double) >= 8,
    "Control law precision: double type must be at least 64 bits (8 bytes)");

static_assert(std::numeric_limits<double>::digits >= IEEE754_DOUBLE_MANTISSA_BITS,
    "Control law precision: double type must have at least 52 mantissa bits");

static_assert(std::numeric_limits<double>::is_iec559,
    "Control law precision: double type must conform to IEEE 754");

/**
 * @brief Static assertion for command resolution capability
 *
 * Per PR-FCC-07: The system shall maintain actuator command resolution of
 * at least 0.1 degrees of control surface deflection. Verifies that epsilon
 * is small enough to distinguish commands at the required resolution.
 */
static_assert(std::numeric_limits<double>::epsilon() < MINIMUM_COMMAND_RESOLUTION_DEG / 1000.0,
    "PR-FCC-07 violation: double epsilon too large for 0.1 degree command resolution");

/**
 * @brief Compile time type alias for control law computations
 *
 * This type alias explicitly documents that control law computations require
 * a minimum of 32-bit floating point precision per PR-FCC-06. The implementation
 * uses double (64-bit) which exceeds this requirement.
 */
using ControlLawFloat = double;

/**
 * Static assertions for ControlLawFloat type
 */
static_assert(sizeof(ControlLawFloat) >= MINIMUM_CONTROL_LAW_TYPE_SIZE_BYTES,
    "PR-FCC-06 violation: ControlLawFloat must be at least 32 bits");

static_assert(std::numeric_limits<ControlLawFloat>::digits >= MINIMUM_CONTROL_LAW_PRECISION_BITS,
    "PR-FCC-06 violation: ControlLawFloat must have at least 23 mantissa bits for control law precision");

/**
 * @brief Helper type trait to verify precision compliance at compile time
 *
 * Can be used in templates to enforce precision requirements on types
 * used in control law computations.
 */
template<typename T>
struct is_precision_compliant {
    static constexpr bool value =
        std::is_floating_point<T>::value &&
        sizeof(T) >= MINIMUM_CONTROL_LAW_TYPE_SIZE_BYTES &&
        std::numeric_limits<T>::digits >= MINIMUM_CONTROL_LAW_PRECISION_BITS;
};

template<typename T>
constexpr bool is_precision_compliant_v = is_precision_compliant<T>::value;

/**
 * @brief Static assertion macro for use in control law functions
 *
 * This macro can be placed in control law computation functions to ensure
 * the computation type meets PR-FCC-06 requirements.
 *
 * Usage:
 *   AP_ASSERT_PRECISION_COMPLIANT(double);
 *   AP_ASSERT_PRECISION_COMPLIANT(ControlLawFloat);
 */
#define AP_ASSERT_PRECISION_COMPLIANT(T) \
    static_assert(ap::precision::is_precision_compliant_v<T>, \
        "PR-FCC-06 violation: Type does not meet 32-bit floating point precision requirement")

/**
 * @brief Verify precision at compile time for a specific type
 *
 * Template function that can be instantiated to verify a type meets
 * precision requirements. Will cause a compile error if the type
 * does not meet the minimum precision.
 */
template<typename T>
constexpr bool verify_precision() {
    static_assert(is_precision_compliant_v<T>,
        "PR-FCC-06 violation: Type does not meet minimum 32-bit floating point precision");
    return true;
}

} // namespace precision
} // namespace ap

#endif // FLOATING_POINT_PRECISION_H
