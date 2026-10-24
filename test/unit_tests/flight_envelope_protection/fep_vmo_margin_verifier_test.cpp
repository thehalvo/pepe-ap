#include <gtest/gtest.h>
#include <limits>

#include "aircraft_configuration.h"
#include "fep_vmo_margin_verifier.h"
#include "flight_envelope_protection.h"

using namespace ap;

namespace {

AircraftConfiguration makeConfiguration(double margin) {
    AircraftConfiguration config(AircraftType::GENERIC_NARROW_BODY);
    config.envelope_limits.max_operating_speed = 350.0;
    config.envelope_limits.vmo_overspeed_margin_knots = margin;
    return config;
}

VMOVerificationResult verifyAtSpeed(
    FEPVMOMarginVerifier& verifier,
    double airspeed,
    double original_elevator,
    double protected_elevator) {
    AircraftState state{};
    state.airspeed = airspeed;

    ControlCommands original{};
    original.elevator = original_elevator;

    ControlCommands protected_commands{};
    protected_commands.elevator = protected_elevator;

    return verifier.verifyVMOProtection(state, original, protected_commands);
}

}

TEST(FEPVMOMarginVerifierTest, RejectsConfigurationBelowRequiredMargin) {
    auto config = makeConfiguration(4.99);
    FEPVMOMarginVerifier verifier(config);

    EXPECT_EQ(StatusCode::INVALID_CONFIGURATION, verifier.initialize());
    EXPECT_FALSE(verifier.isDALACertified());
}

TEST(FEPVMOMarginVerifierTest, RejectsInvalidMarginUpdates) {
    auto config = makeConfiguration(5.0);
    FEPVMOMarginVerifier verifier(config);
    ASSERT_EQ(StatusCode::OK, verifier.initialize());

    EXPECT_FALSE(verifier.verifyMarginConfiguration(4.99));
    EXPECT_FALSE(verifier.verifyMarginConfiguration(350.0));
    EXPECT_FALSE(verifier.verifyMarginConfiguration(std::numeric_limits<double>::quiet_NaN()));
    EXPECT_TRUE(verifier.verifyMarginConfiguration(10.0));
}

TEST(FEPVMOMarginVerifierTest, ProvesProtectionAtRequiredFiveKnotMargin) {
    auto config = makeConfiguration(5.0);
    FEPVMOMarginVerifier verifier(config);
    ASSERT_EQ(StatusCode::OK, verifier.initialize());

    const auto result = verifyAtSpeed(verifier, 345.0, 0.0, -0.1);

    EXPECT_TRUE(result.is_valid);
    EXPECT_TRUE(result.margin_configuration_valid);
    EXPECT_TRUE(result.protection_active);
    EXPECT_TRUE(result.protection_applied);
    EXPECT_TRUE(result.trigger_margin_verified);
    EXPECT_TRUE(result.meets_requirement);
    EXPECT_DOUBLE_EQ(5.0, result.actual_margin);
    EXPECT_DOUBLE_EQ(5.0, result.required_margin);
}

TEST(FEPVMOMarginVerifierTest, RejectsProtectionThatBeginsAfterRequiredMargin) {
    auto config = makeConfiguration(5.0);
    FEPVMOMarginVerifier verifier(config);
    ASSERT_EQ(StatusCode::OK, verifier.initialize());

    const auto result = verifyAtSpeed(verifier, 346.0, 0.0, -0.1);
    const auto continued_result = verifyAtSpeed(verifier, 346.0, 0.0, -0.1);

    EXPECT_FALSE(result.is_valid);
    EXPECT_FALSE(result.trigger_margin_verified);
    EXPECT_FALSE(result.meets_requirement);
    EXPECT_DOUBLE_EQ(4.0, result.actual_margin);
    EXPECT_FALSE(continued_result.is_valid);
    EXPECT_FALSE(continued_result.trigger_margin_verified);
    EXPECT_FALSE(continued_result.meets_requirement);
    EXPECT_EQ(1U, verifier.getFalseNegatives());
    EXPECT_EQ(1U, verifier.getMarginViolations());
}

TEST(FEPVMOMarginVerifierTest, RejectsNoseDownChangeAsOverspeedProtection) {
    auto config = makeConfiguration(5.0);
    FEPVMOMarginVerifier verifier(config);
    ASSERT_EQ(StatusCode::OK, verifier.initialize());

    const auto result = verifyAtSpeed(verifier, 345.0, 0.0, 0.1);

    EXPECT_FALSE(result.protection_applied);
    EXPECT_FALSE(result.is_valid);
    EXPECT_FALSE(result.meets_requirement);
    EXPECT_EQ(1U, verifier.getFalseNegatives());
}

TEST(FEPVMOMarginVerifierTest, RejectsProtectionBelowConfiguredThreshold) {
    auto config = makeConfiguration(5.0);
    FEPVMOMarginVerifier verifier(config);
    ASSERT_EQ(StatusCode::OK, verifier.initialize());

    const auto result = verifyAtSpeed(verifier, 344.99, 0.0, -0.1);

    EXPECT_FALSE(result.is_valid);
    EXPECT_FALSE(result.meets_requirement);
    EXPECT_EQ(1U, verifier.getFalsePositives());
}

TEST(FEPVMOMarginVerifierTest, AllowsLargerMarginAndUsesItsThreshold) {
    auto config = makeConfiguration(10.0);
    FEPVMOMarginVerifier verifier(config);
    ASSERT_EQ(StatusCode::OK, verifier.initialize());

    const auto result = verifyAtSpeed(verifier, 340.0, 0.0, -0.1);

    EXPECT_DOUBLE_EQ(340.0, result.protection_threshold);
    EXPECT_DOUBLE_EQ(10.0, result.actual_margin);
    EXPECT_DOUBLE_EQ(10.0, result.required_margin);
    EXPECT_TRUE(result.trigger_margin_verified);
    EXPECT_TRUE(result.meets_requirement);
}

TEST(FEPVMOMarginVerifierTest, RequiresProtectionAtTheConfiguredLargerMargin) {
    auto config = makeConfiguration(10.0);
    FEPVMOMarginVerifier verifier(config);
    ASSERT_EQ(StatusCode::OK, verifier.initialize());

    const auto result = verifyAtSpeed(verifier, 345.0, 0.0, -0.1);

    EXPECT_TRUE(result.protection_active);
    EXPECT_TRUE(result.protection_applied);
    EXPECT_FALSE(result.trigger_margin_verified);
    EXPECT_FALSE(result.is_valid);
    EXPECT_FALSE(result.meets_requirement);
    EXPECT_DOUBLE_EQ(5.0, result.actual_margin);
    EXPECT_EQ(1U, verifier.getMarginViolations());
}

TEST(StandardFEPVmoMarginTest, RejectsInvalidConfigurationAndMarginUpdate) {
    auto config = makeConfiguration(4.0);
    StandardFEP fep(config);

    EXPECT_EQ(StatusCode::INVALID_CONFIGURATION, fep.initialize());
    EXPECT_EQ(StatusCode::OK, fep.setVMOOverspeedMargin(5.0));
    EXPECT_EQ(StatusCode::OK, fep.initialize());
    EXPECT_EQ(StatusCode::INVALID_CONFIGURATION, fep.setVMOOverspeedMargin(4.99));
}
