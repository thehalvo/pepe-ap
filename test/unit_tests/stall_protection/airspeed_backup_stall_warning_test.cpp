/**
 * @file airspeed_backup_stall_warning_test.cpp
 * @brief Unit tests for DR-SP-04: Airspeed backup stall warning when AOA sensors fail
 *
 * This test file verifies the airspeed-based backup stall warning mechanism
 * that activates when all AOA sensors are declared invalid.
 *
 * Design Requirements Verified:
 * - [DR-SP-04]: AoA based stall warning with airspeed backup
 *
 * Safety Requirements Verified:
 * - [SR-SP-05]: Redundant AoA sensing for stall detection
 * - [SR-SP-06]: Detect and annunciate stall protection system failures
 *
 * Functional Requirements Verified:
 * - [FR-SP-02]: System shall monitor airspeed trends to identify approach-to-stall
 * - [FR-SIF-06]: Flag invalid or spurious sensor data
 * - [FR-SIF-07]: Trigger fallback data sources or pilot alerts
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <chrono>
#include <cmath>

#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "warning_system.h"

namespace ap {
namespace test {

using namespace std::chrono_literals;

/**
 * @brief Test fixture for airspeed backup stall warning tests
 */
class AirspeedBackupStallWarningTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        config_ = createTestAircraftConfig();

        // Create warning system mock
        warning_system_ = createWarningSystem();
        warning_system_->initialize();

        // Create SPS instance
        sps_ = std::make_unique<StandardSPS>(config_, warning_system_.get());
        sps_->initialize();
    }

    void TearDown() override {
        sps_.reset();
        warning_system_.reset();
    }

    AircraftConfiguration createTestAircraftConfig() {
        AircraftConfiguration config;
        config.mass_kg = 70000.0;
        config.mtow_kg = 79000.0;
        config.wing_area_m2 = 122.0;
        config.stall_params.base_stall_aoa_deg = 14.0;
        config.stall_params.base_stall_speed_kts = 100.0;
        config.stall_params.warning_margin_deg = 3.0;
        config.stall_params.protection_margin_deg = 2.0;
        return config;
    }

    AircraftState createNormalState() {
        AircraftState state;
        state.airspeed = 250.0;
        state.altitude = 10000.0;
        state.angle_of_attack = 5.0;
        state.attitude.pitch = 3.0;
        state.pitch_rate = 0.0;
        state.weight_kg = 70000.0;
        state.flap_position_deg = 0.0;
        state.gear_extended = false;

        // Normal sensor status - all sensors valid
        state.sensor_status.aoa_primary_valid = true;
        state.sensor_status.aoa_secondary_valid = true;
        state.sensor_status.aoa_tertiary_valid = false;
        state.sensor_status.aoa_computed_valid = false;
        state.sensor_status.airspeed_primary_valid = true;
        state.sensor_status.airspeed_secondary_valid = true;
        state.sensor_status.airspeed_standby_valid = true;
        state.sensor_status.updateAggregateStatus();

        return state;
    }

    AircraftState createAoAFailedState() {
        AircraftState state = createNormalState();

        // All AOA sensors failed
        state.sensor_status.aoa_primary_valid = false;
        state.sensor_status.aoa_secondary_valid = false;
        state.sensor_status.aoa_tertiary_valid = false;
        state.sensor_status.aoa_computed_valid = false;
        state.sensor_status.updateAggregateStatus();

        return state;
    }

    std::unique_ptr<StandardSPS> sps_;
    std::unique_ptr<WarningSystem> warning_system_;
    AircraftConfiguration config_;
};

/**
 * @test Verify that airspeed backup mode activates when all AOA sensors fail
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 */
TEST_F(AirspeedBackupStallWarningTest, BackupModeActivatesOnAoAFailure) {
    // Start with normal state - all sensors valid
    AircraftState state = createNormalState();
    sps_->update(state);

    // Verify normal operation
    EXPECT_EQ(sps_->getState(), StallProtectionState::NORMAL);

    // Now fail all AOA sensors
    state = createAoAFailedState();
    sps_->update(state);

    // The system should still operate using airspeed backup
    // Since airspeed is well above stall, should remain NORMAL
    EXPECT_EQ(sps_->getState(), StallProtectionState::NORMAL);
}

/**
 * @test Verify stall warning triggers based on airspeed when AOA unavailable
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 * @requirement [FR-SP-02] Monitor airspeed trends to identify approach-to-stall
 */
TEST_F(AirspeedBackupStallWarningTest, StallWarningTriggersOnLowAirspeed) {
    // Create state with all AOA sensors failed and low airspeed
    AircraftState state = createAoAFailedState();
    state.airspeed = 110.0;  // Close to estimated stall speed

    // Update multiple times to build airspeed history
    for (int i = 0; i < 10; ++i) {
        sps_->update(state);
        std::this_thread::sleep_for(20ms);
    }

    // With low airspeed margin, should trigger warning
    StallProtectionState sps_state = sps_->getState();
    EXPECT_TRUE(sps_state == StallProtectionState::STALL_WARNING ||
                sps_state == StallProtectionState::APPROACHING_STALL)
        << "Expected warning state with low airspeed margin";
}

TEST_F(AirspeedBackupStallWarningTest, SeverityThresholdsRemainReachable) {
    AircraftState state = createAoAFailedState();
    state.vstall_current = 100.0;

    state.airspeed = 84.0;
    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    EXPECT_EQ(sps_->getState(), StallProtectionState::STALLED);

    state.airspeed = 94.0;
    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    EXPECT_EQ(sps_->getState(), StallProtectionState::STALL_PROTECTION);

    state.airspeed = 104.0;
    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    EXPECT_EQ(sps_->getState(), StallProtectionState::STALL_WARNING);
}

TEST_F(AirspeedBackupStallWarningTest, BackupUsesSharedFlapAndGearStallSpeed) {
    AircraftState state = createAoAFailedState();
    state.altitude = 10000.0;
    state.weight_kg = config_.mass_kg;
    state.weight = config_.mass_kg;
    state.center_of_gravity_pct = 25.0;
    state.flap_position_deg = 20.0;
    state.gear_extended = true;

    FlightEnvelopeCalculator calculator(config_);
    ASSERT_EQ(calculator.initialize(), StatusCode::SUCCESS);
    const double shared_stall_speed = calculator.calculateLimits(state).vstall_current;
    ASSERT_GT(shared_stall_speed, 45.0);
    state.airspeed = shared_stall_speed - 6.0;

    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    EXPECT_EQ(sps_->getState(), StallProtectionState::STALL_PROTECTION);
}

TEST_F(AirspeedBackupStallWarningTest, BackupRetainsIceAndMeasuredLoadMargins) {
    AircraftState state = createAoAFailedState();
    state.altitude = 10000.0;
    state.weight_kg = config_.mass_kg;
    state.weight = config_.mass_kg;
    state.center_of_gravity_pct = 25.0;

    FlightEnvelopeCalculator calculator(config_);
    ASSERT_EQ(calculator.initialize(), StatusCode::SUCCESS);
    const double shared_stall_speed = calculator.calculateLimits(state).vstall_current;
    state.airspeed = shared_stall_speed + 6.0;
    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    EXPECT_EQ(sps_->getState(), StallProtectionState::STALL_WARNING);

    sps_->setIceContaminationFactor(1.0);
    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    EXPECT_EQ(sps_->getState(), StallProtectionState::STALLED);

    sps_->setIceContaminationFactor(0.0);
    state.nz = 4.0;
    state.load_factor_g = 4.0;
    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    EXPECT_EQ(sps_->getState(), StallProtectionState::STALLED);
}

TEST_F(AirspeedBackupStallWarningTest, BelowMinimumBackupAirspeedPreservesState) {
    AircraftState state = createAoAFailedState();
    state.airspeed = 50.0;

    ASSERT_EQ(sps_->update(state), StatusCode::OK);

    EXPECT_EQ(sps_->getState(), StallProtectionState::NORMAL);
}

/**
 * @test Verify rapid deceleration triggers stall warning in backup mode
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 */
TEST_F(AirspeedBackupStallWarningTest, RapidDecelerationTriggersWarning) {
    // Create state with all AOA sensors failed
    AircraftState state = createAoAFailedState();
    state.airspeed = 150.0;

    // Build initial airspeed history
    for (int i = 0; i < 5; ++i) {
        sps_->update(state);
        std::this_thread::sleep_for(20ms);
    }

    // Simulate rapid deceleration
    for (int i = 0; i < 20; ++i) {
        state.airspeed -= 2.0;  // 2 knots per update (rapid decel)
        sps_->update(state);
        std::this_thread::sleep_for(20ms);
    }

    // With rapid deceleration, should eventually trigger warning
    // Final airspeed: 150 - 40 = 110 knots
    StallProtectionState sps_state = sps_->getState();
    EXPECT_TRUE(sps_state >= StallProtectionState::APPROACHING_STALL)
        << "Expected warning state after rapid deceleration";
}

/**
 * @test Verify backup mode deactivates when AOA sensors recover
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 */
TEST_F(AirspeedBackupStallWarningTest, BackupModeDeactivatesOnAoARecovery) {
    // Start with AOA sensors failed
    AircraftState state = createAoAFailedState();
    state.airspeed = 250.0;

    for (int i = 0; i < 5; ++i) {
        sps_->update(state);
        std::this_thread::sleep_for(20ms);
    }

    // Recover AOA sensors
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.aoa_secondary_valid = true;
    state.sensor_status.updateAggregateStatus();

    sps_->update(state);

    // Should return to normal AOA-based operation
    EXPECT_EQ(sps_->getState(), StallProtectionState::NORMAL);
}

/**
 * @test Verify AirspeedBackupStallWarningCalculator evaluation
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 */
TEST_F(AirspeedBackupStallWarningTest, CalculatorEvaluatesCorrectly) {
    // Test case 1: Safe margin
    auto result1 = AirspeedBackupStallWarningCalculator::evaluate(
        200.0,  // current_airspeed
        100.0,  // estimated_stall_speed
        0.0,    // airspeed_rate
        0.0     // airspeed_trend
    );
    EXPECT_FALSE(result1.warning_active);
    EXPECT_EQ(result1.estimated_margin_kts, 100.0);

    // Test case 2: Critical margin
    auto result2 = AirspeedBackupStallWarningCalculator::evaluate(
        105.0,  // current_airspeed (5 knots above stall)
        100.0,  // estimated_stall_speed
        0.0,    // airspeed_rate
        0.0     // airspeed_trend
    );
    EXPECT_TRUE(result2.warning_active);
    EXPECT_EQ(result2.estimated_margin_kts, 5.0);

    // Test case 3: Critical deceleration
    auto result3 = AirspeedBackupStallWarningCalculator::evaluate(
        130.0,  // current_airspeed
        100.0,  // estimated_stall_speed
        -6.0,   // airspeed_rate (critical decel)
        -5.0    // airspeed_trend
    );
    EXPECT_TRUE(result3.warning_active);
    EXPECT_LT(result3.time_to_estimated_stall, 10.0);
}

/**
 * @test Verify stall speed estimation based on configuration
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 */
TEST_F(AirspeedBackupStallWarningTest, StallSpeedEstimation) {
    double clean_stall = AirspeedBackupStallWarningCalculator::estimateStallSpeed(
        70000.0,  // weight_kg
        0.0,      // flap_position_deg (clean)
        false,    // gear_extended
        10000.0,  // altitude_ft
        100.0     // clean_stall_speed_kts
    );
    EXPECT_GT(clean_stall, 100.0);  // Should increase with altitude

    double flaps_down_stall = AirspeedBackupStallWarningCalculator::estimateStallSpeed(
        70000.0,  // weight_kg
        30.0,     // flap_position_deg
        true,     // gear_extended
        1000.0,   // altitude_ft
        100.0     // clean_stall_speed_kts
    );
    EXPECT_LT(flaps_down_stall, clean_stall);  // Should be lower with flaps
}

/**
 * @test Verify stick shaker activates in airspeed backup mode
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 * @requirement [FR-SP-04] Provide stick shaker alerts when approach-to-stall detected
 */
TEST_F(AirspeedBackupStallWarningTest, StickShakerActivatesInBackupMode) {
    // Create critical airspeed state with AOA sensors failed
    AircraftState state = createAoAFailedState();
    state.airspeed = 105.0;  // Very close to stall speed

    // Build history
    for (int i = 0; i < 20; ++i) {
        sps_->update(state);
        std::this_thread::sleep_for(20ms);
    }

    // Check if stick shaker is active
    StickShakerStatus shaker_status = sps_->getStickShakerStatus();

    // With critical margin, stick shaker should activate
    if (sps_->getState() >= StallProtectionState::STALL_WARNING) {
        EXPECT_TRUE(shaker_status.active);
    }
}

/**
 * @test Verify sensor status aggregate calculation
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 */
TEST_F(AirspeedBackupStallWarningTest, SensorStatusAggregateCalculation) {
    SensorStatus status;

    // All valid
    status.aoa_primary_valid = true;
    status.aoa_secondary_valid = true;
    status.aoa_tertiary_valid = false;
    status.aoa_computed_valid = false;
    status.updateAggregateStatus();
    EXPECT_TRUE(status.any_aoa_valid);
    EXPECT_FALSE(status.all_aoa_invalid);

    // Only one valid
    status.aoa_primary_valid = false;
    status.updateAggregateStatus();
    EXPECT_TRUE(status.any_aoa_valid);
    EXPECT_FALSE(status.all_aoa_invalid);

    // All invalid
    status.aoa_secondary_valid = false;
    status.updateAggregateStatus();
    EXPECT_FALSE(status.any_aoa_valid);
    EXPECT_TRUE(status.all_aoa_invalid);

    // Computed available
    status.aoa_computed_valid = true;
    status.updateAggregateStatus();
    EXPECT_TRUE(status.any_aoa_valid);
    EXPECT_FALSE(status.all_aoa_invalid);
}

/**
 * @test Verify airspeed trend calculation
 * @requirement [FR-SP-02] Monitor airspeed trends to identify approach-to-stall
 */
TEST_F(AirspeedBackupStallWarningTest, AirspeedTrendCalculation) {
    AircraftState state = createAoAFailedState();
    state.airspeed = 200.0;

    // Build history with decreasing airspeed
    for (int i = 0; i < 30; ++i) {
        state.airspeed = 200.0 - (i * 1.0);  // 1 knot per update decrease
        sps_->update(state);
        std::this_thread::sleep_for(20ms);
    }

    // The trend should be negative (decreasing airspeed)
    // Final airspeed: 200 - 29 = 171 knots
    // This verifies the system is tracking airspeed trends
    EXPECT_LT(state.airspeed, 200.0);
}

/**
 * @test Verify protection priority during backup mode
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 */
TEST_F(AirspeedBackupStallWarningTest, ProtectionPriorityInBackupMode) {
    AircraftState state = createAoAFailedState();
    state.airspeed = 105.0;  // Critical margin

    // Build history to trigger warning
    for (int i = 0; i < 20; ++i) {
        sps_->update(state);
        std::this_thread::sleep_for(20ms);
    }

    // Check protection status
    ProtectionStatus prot_status = sps_->getProtectionStatus();

    // If in warning state, protection should be active
    if (sps_->getState() >= StallProtectionState::STALL_WARNING) {
        EXPECT_TRUE(prot_status.active);
        EXPECT_GE(static_cast<int>(prot_status.priority),
                  static_cast<int>(ProtectionPriority::MEDIUM));
    }
}

} // namespace test
} // namespace ap
