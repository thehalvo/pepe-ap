/**
 * @file afdm_sensor_input_validator_test.cpp
 * @brief Unit tests for AFDM Sensor Input Validator per IR-AFDM-06
 *
 * Tests the independent sensor input validation functionality that provides
 * cross-check and reasonableness validation of sensor inputs within AFDM
 * before using them for mode logic and flight director guidance computations.
 *
 * Requirements Tested:
 * - IR-AFDM-06: Independent validation of aircraft state from sensor fusion
 * - SR-FCC-03: Detect input data discrepancies within 100 ms
 * - SR-FCC-04: Alert pilot when sensor discrepancies detected
 * - DR-SIF-01: Input data validation with range, rate, and cross-checks
 *
 * DAL: B
 */

#include <gtest/gtest.h>
#include "afdm_sensor_input_validator.h"
#include "ap_types.h"
#include <algorithm>
#include <chrono>
#include <thread>
#include <atomic>

namespace ap {
namespace test {

/**
 * @brief Test fixture for AFDM Sensor Input Validator tests
 */
class AFDMSensorInputValidatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create validator with default configuration
        AFDMSensorInputValidator::ValidationConfig config;
        validator_ = std::make_unique<AFDMSensorInputValidator>(config);
        ASSERT_EQ(validator_->initialize(), StatusCode::SUCCESS);
    }

    void TearDown() override {
        validator_.reset();
    }

    /**
     * @brief Create a valid nominal AircraftState for testing
     */
    AircraftState createNominalState() {
        AircraftState state;
        state.airspeed = 250.0;           // 250 knots
        state.altitude = 35000.0;         // FL350
        state.attitude.pitch = 2.0;       // 2 degrees pitch up
        state.attitude.roll = 0.0;        // Wings level
        state.attitude.yaw = 90.0;        // Heading east
        state.angle_of_attack = 4.0;      // 4 degrees AoA
        state.pitch_rate = 0.0;
        state.roll_rate = 0.0;
        state.yaw_rate = 0.0;
        state.vertical_speed = 0.0;       // Level flight
        state.ground_speed = 450.0;       // 450 knots groundspeed
        state.heading = 90.0;
        state.track = 92.0;               // Slight drift from wind
        state.temperature_c = -56.0;      // ISA at FL350
        return state;
    }

    std::unique_ptr<AFDMSensorInputValidator> validator_;
};

// =============================================================================
// IR-AFDM-06: Basic Initialization and Operation Tests
// =============================================================================

/**
 * @test Verify validator initializes correctly
 * @requirement IR-AFDM-06
 */
TEST_F(AFDMSensorInputValidatorTest, InitializationSucceeds) {
    AFDMSensorInputValidator validator;
    EXPECT_EQ(validator.initialize(), StatusCode::SUCCESS);
}

/**
 * @test Verify nominal state passes all validation checks
 * @requirement IR-AFDM-06
 */
TEST_F(AFDMSensorInputValidatorTest, NominalStatePassesValidation) {
    AircraftState state = createNominalState();

    auto result = validator_->validateAircraftState(state);

    EXPECT_TRUE(result.all_valid);
    EXPECT_TRUE(result.critical_valid);
    EXPECT_GE(result.overall_confidence, 0.9);
    EXPECT_TRUE(result.failures.empty());
}

/**
 * @test Verify isStateValidForAutopilot returns true for nominal state
 * @requirement IR-AFDM-06
 */
TEST_F(AFDMSensorInputValidatorTest, IsStateValidForAutopilotNominal) {
    AircraftState state = createNominalState();

    EXPECT_TRUE(validator_->isStateValidForAutopilot(state));
}

TEST_F(AFDMSensorInputValidatorTest, MissingCriticalSensorStatusIsRejected) {
    AircraftState state = createNominalState();
    state.sensor_validity_flags = 0U;

    const auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.all_valid);
    EXPECT_FALSE(result.critical_valid);
    EXPECT_NE(
        std::find(
            result.failures.begin(),
            result.failures.end(),
            AFDMSensorInputValidator::ValidationFailureType::SENSOR_STATUS_INVALID),
        result.failures.end());
    EXPECT_EQ(validator_->getStatistics().sensor_status_failures, 1U);
}

// =============================================================================
// DR-SIF-01: Range Validation Tests
// =============================================================================

/**
 * @test Verify airspeed out of range is detected
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, AirspeedRangeExceeded) {
    AircraftState state = createNominalState();
    state.airspeed = 700.0;  // Exceeds max airspeed

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.critical_valid);
    EXPECT_FALSE(result.airspeed_validation.valid);

    // Check that the failure was recorded
    bool found_range_failure = false;
    for (const auto& failure : result.failures) {
        if (failure == AFDMSensorInputValidator::ValidationFailureType::RANGE_EXCEEDED) {
            found_range_failure = true;
            break;
        }
    }
    EXPECT_TRUE(found_range_failure);
}

/**
 * @test Verify negative airspeed is detected
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, NegativeAirspeedDetected) {
    AircraftState state = createNominalState();
    state.airspeed = -50.0;  // Impossible negative airspeed

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.critical_valid);
    EXPECT_FALSE(result.airspeed_validation.valid);
}

/**
 * @test Verify altitude out of range is detected
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, AltitudeRangeExceeded) {
    AircraftState state = createNominalState();
    state.altitude = 70000.0;  // Exceeds max altitude

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.critical_valid);
    EXPECT_FALSE(result.altitude_validation.valid);
}

/**
 * @test Verify pitch angle out of range is detected
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, PitchAngleRangeExceeded) {
    AircraftState state = createNominalState();
    state.attitude.pitch = 95.0;  // Beyond 90 degrees

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.critical_valid);
    EXPECT_FALSE(result.attitude_pitch_validation.valid);
}

/**
 * @test Verify roll angle out of range is detected
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, RollAngleRangeExceeded) {
    AircraftState state = createNominalState();
    state.attitude.roll = 100.0;  // Beyond max roll

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.critical_valid);
    EXPECT_FALSE(result.attitude_roll_validation.valid);
}

/**
 * @test Verify angle of attack out of range is detected
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, AoARangeExceeded) {
    AircraftState state = createNominalState();
    state.angle_of_attack = 50.0;  // Beyond max AoA

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.critical_valid);
    EXPECT_FALSE(result.angle_of_attack_validation.valid);
}

/**
 * @test Verify vertical speed out of range is detected
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, VerticalSpeedRangeExceeded) {
    AircraftState state = createNominalState();
    state.vertical_speed = 15000.0;  // Exceeds max VS

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.vertical_speed_validation.valid);
}

/**
 * @test Verify NaN values are detected
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, NaNValueDetected) {
    AircraftState state = createNominalState();
    state.airspeed = std::numeric_limits<double>::quiet_NaN();

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.critical_valid);
    EXPECT_FALSE(result.airspeed_validation.valid);
}

/**
 * @test Verify infinity values are detected
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, InfinityValueDetected) {
    AircraftState state = createNominalState();
    state.altitude = std::numeric_limits<double>::infinity();

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.critical_valid);
    EXPECT_FALSE(result.altitude_validation.valid);
}

// =============================================================================
// DR-SIF-01: Rate of Change Validation Tests
// =============================================================================

/**
 * @test Verify airspeed rate exceeding limits is detected
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, AirspeedRateExceeded) {
    // First, validate a nominal state to establish history
    AircraftState state1 = createNominalState();
    state1.airspeed = 250.0;
    validator_->validateAircraftState(state1);

    // Wait a short time and submit a state with impossible acceleration
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    AircraftState state2 = createNominalState();
    state2.airspeed = 350.0;  // 100 knot change in 50ms = 2000 kts/s

    auto result = validator_->validateAircraftState(state2);

    // Check for rate exceeded failure
    bool found_rate_failure = false;
    for (const auto& failure : result.failures) {
        if (failure == AFDMSensorInputValidator::ValidationFailureType::RATE_EXCEEDED) {
            found_rate_failure = true;
            break;
        }
    }
    EXPECT_TRUE(found_rate_failure);
}

// =============================================================================
// DR-SIF-01: Cross-Check Consistency Validation Tests
// =============================================================================

/**
 * @test Verify airspeed/altitude consistency check
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, AirspeedAltitudeConsistencyCheck) {
    AircraftState state = createNominalState();
    // Very high airspeed at very high altitude is suspicious
    state.altitude = 45000.0;
    state.airspeed = 500.0;  // 500 KIAS at FL450 is impossible

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.airspeed_altitude_consistent);
}

/**
 * @test Verify vertical speed vs pitch consistency check
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, VerticalSpeedPitchConsistencyCheck) {
    AircraftState state = createNominalState();
    state.airspeed = 250.0;
    state.attitude.pitch = 15.0;     // 15 degrees pitch up
    state.vertical_speed = -2000.0;  // But descending at 2000 fpm

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.vertical_speed_pitch_consistent);
}

/**
 * @test Verify track vs heading consistency check with reasonable wind
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, TrackHeadingConsistencyCheckPasses) {
    AircraftState state = createNominalState();
    state.heading = 90.0;
    state.track = 100.0;  // 10 degree drift is reasonable with wind
    state.airspeed = 200.0;
    state.ground_speed = 220.0;

    auto result = validator_->validateAircraftState(state);

    EXPECT_TRUE(result.ground_track_heading_consistent);
}

/**
 * @test Verify track vs heading consistency check fails with excessive drift
 * @requirement DR-SIF-01
 */
TEST_F(AFDMSensorInputValidatorTest, TrackHeadingConsistencyCheckFails) {
    AircraftState state = createNominalState();
    state.heading = 90.0;
    state.track = 180.0;  // 90 degree drift is unreasonable
    state.airspeed = 200.0;
    state.ground_speed = 200.0;

    auto result = validator_->validateAircraftState(state);

    EXPECT_FALSE(result.ground_track_heading_consistent);
}

// =============================================================================
// SR-FCC-03: Timing Compliance Tests
// =============================================================================

/**
 * @test Verify validation completes within 100ms timing requirement
 * @requirement SR-FCC-03
 */
TEST_F(AFDMSensorInputValidatorTest, ValidationTimingCompliance) {
    AircraftState state = createNominalState();

    // Run multiple validations to get reliable timing
    const int iterations = 100;
    double max_time_ms = 0.0;
    double total_time_ms = 0.0;

    for (int i = 0; i < iterations; ++i) {
        auto result = validator_->validateAircraftState(state);
        total_time_ms += result.validation_latency_ms;
        max_time_ms = std::max(max_time_ms, result.validation_latency_ms);
        EXPECT_TRUE(result.timing_compliant) << "Validation " << i << " exceeded 100ms limit";
    }

    double avg_time_ms = total_time_ms / iterations;

    // Average should be well under 100ms, typically < 1ms
    EXPECT_LT(avg_time_ms, 10.0) << "Average validation time exceeded 10ms";
    EXPECT_LT(max_time_ms, 100.0) << "Max validation time exceeded 100ms";
}

/**
 * @test Verify timing statistics are tracked correctly
 * @requirement SR-FCC-03
 */
TEST_F(AFDMSensorInputValidatorTest, TimingStatisticsTracking) {
    AircraftState state = createNominalState();

    // Run several validations
    for (int i = 0; i < 10; ++i) {
        validator_->validateAircraftState(state);
    }

    auto stats = validator_->getStatistics();

    EXPECT_EQ(stats.total_validations, 10);
    EXPECT_GE(stats.average_validation_time_ms, 0.0);
    EXPECT_LT(stats.average_validation_time_ms, 100.0);
    EXPECT_EQ(stats.sr_fcc_03_compliance_rate, 100.0);
}

// =============================================================================
// SR-FCC-04: Failure Callback Tests
// =============================================================================

/**
 * @test Verify failure callback is invoked on validation failure
 * @requirement SR-FCC-04
 */
TEST_F(AFDMSensorInputValidatorTest, FailureCallbackInvoked) {
    std::atomic<int> callback_count{0};
    bool callback_invoked = false;

    validator_->registerFailureCallback([&callback_count, &callback_invoked](
        const AFDMSensorInputValidator::ValidationResult& result) {
        callback_invoked = true;
        callback_count++;
    });

    // Create an invalid state
    AircraftState invalid_state = createNominalState();
    invalid_state.airspeed = 700.0;  // Invalid

    // Submit multiple invalid states to trigger callback (requires consecutive failures)
    for (int i = 0; i < 5; ++i) {
        validator_->validateAircraftState(invalid_state);
    }

    EXPECT_TRUE(callback_invoked);
    EXPECT_GE(callback_count.load(), 1);
}

// =============================================================================
// Configuration Tests
// =============================================================================

/**
 * @test Verify configuration can be updated
 */
TEST_F(AFDMSensorInputValidatorTest, ConfigurationUpdate) {
    AFDMSensorInputValidator::ValidationConfig new_config;
    new_config.max_airspeed_kts = 400.0;  // Lower limit
    new_config.max_altitude_ft = 40000.0;

    validator_->setConfig(new_config);

    auto config = validator_->getConfig();
    EXPECT_EQ(config.max_airspeed_kts, 400.0);
    EXPECT_EQ(config.max_altitude_ft, 40000.0);
}

/**
 * @test Verify custom config affects validation
 */
TEST_F(AFDMSensorInputValidatorTest, CustomConfigAffectsValidation) {
    AFDMSensorInputValidator::ValidationConfig strict_config;
    strict_config.max_airspeed_kts = 200.0;  // Very strict

    AFDMSensorInputValidator strict_validator(strict_config);
    strict_validator.initialize();

    AircraftState state = createNominalState();
    state.airspeed = 250.0;  // Valid with default, invalid with strict

    auto result = strict_validator.validateAircraftState(state);

    EXPECT_FALSE(result.airspeed_validation.valid);
}

// =============================================================================
// Statistics and Reporting Tests
// =============================================================================

/**
 * @test Verify statistics are tracked correctly
 */
TEST_F(AFDMSensorInputValidatorTest, StatisticsTracking) {
    AircraftState valid_state = createNominalState();
    AircraftState invalid_state = createNominalState();
    invalid_state.airspeed = 700.0;

    // Submit some valid and invalid states
    validator_->validateAircraftState(valid_state);
    validator_->validateAircraftState(valid_state);
    validator_->validateAircraftState(invalid_state);

    auto stats = validator_->getStatistics();

    EXPECT_EQ(stats.total_validations, 3);
    EXPECT_EQ(stats.successful_validations, 2);
    EXPECT_EQ(stats.failed_validations, 1);
    EXPECT_GE(stats.range_failures, 1);
}

/**
 * @test Verify statistics can be reset
 */
TEST_F(AFDMSensorInputValidatorTest, StatisticsReset) {
    AircraftState state = createNominalState();
    validator_->validateAircraftState(state);

    auto stats_before = validator_->getStatistics();
    EXPECT_GT(stats_before.total_validations, 0);

    validator_->resetStatistics();

    auto stats_after = validator_->getStatistics();
    EXPECT_EQ(stats_after.total_validations, 0);
}

/**
 * @test Verify compliance report generation
 */
TEST_F(AFDMSensorInputValidatorTest, ComplianceReportGeneration) {
    AircraftState state = createNominalState();
    validator_->validateAircraftState(state);

    std::string report = validator_->generateComplianceReport();

    // Report should contain key compliance information
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("IR-AFDM-06"), std::string::npos);
    EXPECT_NE(report.find("SR-FCC-03"), std::string::npos);
}

/**
 * @test Verify last validation result is accessible
 */
TEST_F(AFDMSensorInputValidatorTest, LastValidationResultAccessible) {
    AircraftState state = createNominalState();
    state.airspeed = 200.0;

    validator_->validateAircraftState(state);

    auto last_result = validator_->getLastValidationResult();

    EXPECT_EQ(last_result.airspeed_validation.value, 200.0);
}

/**
 * @test Verify validation health check
 */
TEST_F(AFDMSensorInputValidatorTest, ValidationHealthCheck) {
    // Initially should be healthy
    EXPECT_TRUE(validator_->isValidationHealthy());

    // Submit multiple failing states
    AircraftState invalid_state = createNominalState();
    invalid_state.airspeed = 700.0;

    for (int i = 0; i < 5; ++i) {
        validator_->validateAircraftState(invalid_state);
    }

    // After consecutive failures, should report unhealthy
    EXPECT_FALSE(validator_->isValidationHealthy());

    // Submit a valid state to recover
    AircraftState valid_state = createNominalState();
    validator_->validateAircraftState(valid_state);

    // Should be healthy again
    EXPECT_TRUE(validator_->isValidationHealthy());
}

// =============================================================================
// Edge Cases and Boundary Tests
// =============================================================================

/**
 * @test Verify validation with all parameters at boundary values
 */
TEST_F(AFDMSensorInputValidatorTest, BoundaryValues) {
    auto config = validator_->getConfig();

    AircraftState state;
    state.airspeed = config.max_airspeed_kts;  // At max, should pass
    state.altitude = config.max_altitude_ft;    // At max, should pass
    state.attitude.pitch = config.max_pitch_deg; // At max, should pass
    state.attitude.roll = config.max_roll_deg;   // At max, should pass
    state.angle_of_attack = config.max_aoa_deg;  // At max, should pass
    state.vertical_speed = config.max_vertical_speed_fpm;
    state.ground_speed = 450.0;
    state.heading = 360.0;  // Should normalize
    state.track = 0.0;
    state.temperature_c = -56.0;

    auto result = validator_->validateAircraftState(state);

    // Values at boundary should still be valid
    EXPECT_TRUE(result.airspeed_validation.valid);
    EXPECT_TRUE(result.altitude_validation.valid);
    EXPECT_TRUE(result.attitude_pitch_validation.valid);
    EXPECT_TRUE(result.attitude_roll_validation.valid);
    EXPECT_TRUE(result.angle_of_attack_validation.valid);
}

/**
 * @test Verify validation on ground (low speed)
 */
TEST_F(AFDMSensorInputValidatorTest, OnGroundValidation) {
    AircraftState state;
    state.airspeed = 0.0;
    state.altitude = 0.0;
    state.attitude.pitch = 0.0;
    state.attitude.roll = 0.0;
    state.attitude.yaw = 0.0;
    state.angle_of_attack = 0.0;
    state.pitch_rate = 0.0;
    state.roll_rate = 0.0;
    state.yaw_rate = 0.0;
    state.vertical_speed = 0.0;
    state.ground_speed = 0.0;
    state.heading = 0.0;
    state.track = 0.0;
    state.temperature_c = 15.0;
    state.on_ground = true;

    auto result = validator_->validateAircraftState(state);

    EXPECT_TRUE(result.critical_valid);
}

/**
 * @test Verify rapid succession of validations
 */
TEST_F(AFDMSensorInputValidatorTest, RapidSuccessionValidation) {
    AircraftState state = createNominalState();

    // Simulate high frequency updates
    for (int i = 0; i < 1000; ++i) {
        state.airspeed = 200.0 + (i % 50);  // Varying airspeed
        auto result = validator_->validateAircraftState(state);
        EXPECT_TRUE(result.critical_valid);
    }

    auto stats = validator_->getStatistics();
    EXPECT_EQ(stats.total_validations, 1000);
}

} // namespace test
} // namespace ap
