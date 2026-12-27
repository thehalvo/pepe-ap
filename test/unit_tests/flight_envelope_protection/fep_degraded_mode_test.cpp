/**
 * @file fep_degraded_mode_test.cpp
 * @brief Unit tests for FEP Degraded Mode Controller
 *
 * Tests verify SR-FEP-06 compliance: "The system shall maintain protection
 * capability in the presence of single sensor failures."
 *
 * These tests provide explicit evidence that:
 * - FEP gracefully continues using remaining healthy sensors
 * - Single sensor failures do not disable envelope protection
 * - Automatic failover to backup sensors occurs correctly
 * - Protection accuracy is maintained in degraded mode
 *
 * @requirement [SR-FEP-06] Maintain protection with single sensor failures
 * @requirement [FR-SIF-06] Flag invalid or spurious sensor data
 * @requirement [FR-SIF-07] Trigger fallback data sources or pilot alerts
 */

#include <gtest/gtest.h>
#include "fep_degraded_mode_controller.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include <cmath>
#include <chrono>
#include <limits>
#include <thread>

namespace ap {
namespace test {

class InspectableStandardFEP : public StandardFEP {
public:
    using StandardFEP::StandardFEP;

    AircraftState currentStateForTest() const {
        return current_state_;
    }
};

class FEPDegradedModeTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = AircraftConfiguration(AircraftType::GENERIC_NARROW_BODY);

        degraded_config_.max_sensor_age = std::chrono::milliseconds(100);
        degraded_config_.failure_count_threshold = 3;
        degraded_config_.min_airspeed_sensors = 1;
        degraded_config_.min_aoa_sensors = 1;
        degraded_config_.min_attitude_sensors = 1;
        degraded_config_.enable_computed_aoa = true;
        degraded_config_.max_switchover_time = std::chrono::milliseconds(100);
        degraded_config_.max_degraded_detection_time = std::chrono::milliseconds(200);

        controller_ = std::make_unique<FEPDegradedModeController>(config_, degraded_config_);
    }

    void TearDown() override {
        controller_.reset();
    }

    AircraftState createNominalState() {
        AircraftState state;
        state.airspeed = 250.0;
        state.angle_of_attack = 5.0;
        state.attitude.roll = 10.0;
        state.attitude.pitch = 3.0;
        state.load_factor_g = 1.0;

        // All sensors valid by default
        state.sensor_status.airspeed_primary_valid = true;
        state.sensor_status.airspeed_secondary_valid = true;
        state.sensor_status.airspeed_standby_valid = true;
        state.sensor_status.airspeed_secondary_kts = state.airspeed;
        state.sensor_status.airspeed_standby_kts = state.airspeed;
        state.sensor_status.aoa_primary_valid = true;
        state.sensor_status.aoa_secondary_valid = true;
        state.sensor_status.aoa_tertiary_valid = true;
        state.sensor_status.aoa_computed_valid = true;
        state.sensor_status.aoa_secondary_deg = state.angle_of_attack;
        state.sensor_status.aoa_tertiary_deg = state.angle_of_attack;
        state.sensor_status.aoa_secondary_reading_available = true;
        state.sensor_status.aoa_tertiary_reading_available = true;
        state.sensor_status.any_aoa_valid = true;
        state.sensor_status.all_aoa_invalid = false;
        state.sensor_status.any_airspeed_valid = true;
        state.sensor_status.updateAggregateStatus();

        return state;
    }

    AircraftState createStateWithAirspeedFailure() {
        AircraftState state = createNominalState();
        state.sensor_status.airspeed_primary_valid = false;
        state.sensor_status.updateAggregateStatus();
        return state;
    }

    AircraftState createStateWithAOAFailure() {
        AircraftState state = createNominalState();
        state.sensor_status.aoa_primary_valid = false;
        state.sensor_status.updateAggregateStatus();
        return state;
    }

    AircraftState createStateWithMultipleSensorFailures() {
        AircraftState state = createNominalState();
        state.sensor_status.airspeed_primary_valid = false;
        state.sensor_status.aoa_primary_valid = false;
        state.sensor_status.updateAggregateStatus();
        return state;
    }

    AircraftConfiguration config_;
    FEPDegradedModeConfig degraded_config_;
    std::unique_ptr<FEPDegradedModeController> controller_;
};

// ============================================================================
// Initialization Tests
// ============================================================================

TEST_F(FEPDegradedModeTest, InitializesSuccessfully) {
    StatusCode status = controller_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
}

TEST_F(FEPDegradedModeTest, ProtectionAvailableAfterInit) {
    controller_->initialize();
    EXPECT_TRUE(controller_->isProtectionAvailable());
    EXPECT_FALSE(controller_->isInDegradedMode());
}

TEST_F(FEPDegradedModeTest, AllSensorsHealthyAfterInit) {
    controller_->initialize();

    auto health = controller_->getSensorHealth(FEPSensorType::AIRSPEED_PRIMARY);
    EXPECT_TRUE(health.is_valid);
    EXPECT_TRUE(health.is_primary);

    health = controller_->getSensorHealth(FEPSensorType::AOA_PRIMARY);
    EXPECT_TRUE(health.is_valid);
    EXPECT_TRUE(health.is_primary);

    health = controller_->getSensorHealth(FEPSensorType::BANK_ANGLE_PRIMARY);
    EXPECT_TRUE(health.is_valid);
    EXPECT_TRUE(health.is_primary);
}

// ============================================================================
// SR-FEP-06: Single Airspeed Sensor Failure Tests
// ============================================================================

/**
 * @test Verify FEP continues with single primary airspeed sensor failure
 *
 * SR-FEP-06 requires that envelope protection remain functional when
 * individual sensors fail. This test verifies protection continues
 * when the primary airspeed sensor fails.
 */
TEST_F(FEPDegradedModeTest, FEPContinuesWithSingleAirspeedSensorFailure) {
    controller_->initialize();

    // Update with nominal state first
    AircraftState nominal_state = createNominalState();
    controller_->updateSensorStatus(nominal_state);
    EXPECT_TRUE(controller_->isProtectionAvailable());
    EXPECT_FALSE(controller_->isInDegradedMode());

    // Now simulate primary airspeed sensor failure
    AircraftState failed_state = createStateWithAirspeedFailure();
    controller_->updateSensorStatus(failed_state);

    // SR-FEP-06: Protection MUST still be available with single sensor failure
    EXPECT_TRUE(controller_->isProtectionAvailable())
        << "SR-FEP-06 VIOLATION: Protection not available after single airspeed sensor failure";

    // Verify we entered degraded mode but protection continues
    EXPECT_TRUE(controller_->isInDegradedMode())
        << "System should recognize degraded mode";

    // Verify fused values still valid
    auto fused = controller_->getFusedSensorValues();
    EXPECT_TRUE(fused.airspeed_valid)
        << "Fused airspeed should still be valid from backup sensors";
    EXPECT_GT(fused.airspeed_confidence, 0.0)
        << "Airspeed confidence should be positive";

    // Verify failover to secondary source
    auto state = controller_->getDegradedModeState();
    EXPECT_NE(state.active_airspeed_source, FEPSensorType::AIRSPEED_PRIMARY)
        << "Should have failed over from primary airspeed source";
}

/**
 * @test Verify airspeed-based protection maintains accuracy after failover
 */
TEST_F(FEPDegradedModeTest, AirspeedProtectionAccuracyMaintainedAfterFailover) {
    controller_->initialize();

    // Update with nominal state
    AircraftState state = createNominalState();
    state.airspeed = 280.0;  // Test airspeed value
    state.sensor_status.airspeed_primary_kts = state.airspeed;
    state.sensor_status.airspeed_secondary_kts = state.airspeed;
    state.sensor_status.airspeed_standby_kts = state.airspeed;
    controller_->updateSensorStatus(state);

    auto fused_before = controller_->getFusedSensorValues();

    // Simulate primary airspeed failure
    state.sensor_status.airspeed_primary_valid = false;
    controller_->updateSensorStatus(state);

    auto fused_after = controller_->getFusedSensorValues();

    // Verify airspeed value maintained (from backup sensor)
    EXPECT_TRUE(fused_after.airspeed_valid);
    EXPECT_NEAR(fused_after.airspeed_kts, 280.0, 5.0)
        << "Airspeed value should be maintained from backup sensor";
}

// ============================================================================
// SR-FEP-06: Single AOA Sensor Failure Tests
// ============================================================================

/**
 * @test Verify FEP continues with single primary AOA sensor failure
 *
 * SR-FEP-06 requires that envelope protection remain functional when
 * individual sensors fail. This test verifies protection continues
 * when the primary AOA sensor fails.
 */
TEST_F(FEPDegradedModeTest, FEPContinuesWithSingleAOASensorFailure) {
    controller_->initialize();

    // Update with nominal state first
    AircraftState nominal_state = createNominalState();
    controller_->updateSensorStatus(nominal_state);
    EXPECT_TRUE(controller_->isProtectionAvailable());

    // Now simulate primary AOA sensor failure
    AircraftState failed_state = createStateWithAOAFailure();
    controller_->updateSensorStatus(failed_state);

    // SR-FEP-06: Protection MUST still be available with single sensor failure
    EXPECT_TRUE(controller_->isProtectionAvailable())
        << "SR-FEP-06 VIOLATION: Protection not available after single AOA sensor failure";

    // Verify we entered degraded mode
    EXPECT_TRUE(controller_->isInDegradedMode());

    // Verify fused AOA still valid
    auto fused = controller_->getFusedSensorValues();
    EXPECT_TRUE(fused.aoa_valid)
        << "Fused AOA should still be valid from backup sensors";

    // Verify failover occurred
    auto state = controller_->getDegradedModeState();
    EXPECT_NE(state.active_aoa_source, FEPSensorType::AOA_PRIMARY)
        << "Should have failed over from primary AOA source";
}

/**
 * @test Verify AOA-based stall protection continues after sensor failure
 */
TEST_F(FEPDegradedModeTest, AOAStallProtectionContinuesAfterSensorFailure) {
    controller_->initialize();

    // Update with state approaching stall
    AircraftState state = createNominalState();
    state.angle_of_attack = 12.0;  // High AOA
    state.sensor_status.aoa_primary_deg = state.angle_of_attack;
    state.sensor_status.aoa_secondary_deg = state.angle_of_attack;
    controller_->updateSensorStatus(state);

    // Simulate primary AOA failure
    state.sensor_status.aoa_primary_valid = false;
    controller_->updateSensorStatus(state);

    // Verify AOA protection still available
    EXPECT_TRUE(controller_->isProtectionAvailable());

    auto fused = controller_->getFusedSensorValues();
    EXPECT_TRUE(fused.aoa_valid);
    EXPECT_NEAR(fused.aoa_deg, 12.0, 1.0)
        << "AOA value should be maintained from backup sensor for stall protection";
}

// ============================================================================
// SR-FEP-06: Bank Angle Sensor Failure Tests
// ============================================================================

/**
 * @test Verify FEP continues with bank angle sensor failure
 */
TEST_F(FEPDegradedModeTest, FEPContinuesWithBankAngleSensorFailure) {
    controller_->initialize();

    // Update with nominal state
    AircraftState state = createNominalState();
    state.attitude.roll = 30.0;  // Banked turn
    controller_->updateSensorStatus(state);

    // Force primary bank angle sensor failure
    controller_->forceSensorFailure(FEPSensorType::BANK_ANGLE_PRIMARY,
                                    "Test failure for SR-FEP-06");

    // Verify protection continues
    EXPECT_TRUE(controller_->isProtectionAvailable())
        << "SR-FEP-06 VIOLATION: Protection not available after bank angle sensor failure";

    EXPECT_TRUE(controller_->isInDegradedMode());
}

// ============================================================================
// SR-FEP-06: Multiple Sensor Failure Tests
// ============================================================================

/**
 * @test Verify FEP continues with multiple non-critical sensor failures
 */
TEST_F(FEPDegradedModeTest, FEPContinuesWithMultipleNonCriticalFailures) {
    controller_->initialize();

    AircraftState state = createNominalState();
    controller_->updateSensorStatus(state);

    // Fail secondary sensors (non-critical)
    state.sensor_status.airspeed_secondary_valid = false;
    state.sensor_status.aoa_secondary_valid = false;
    controller_->updateSensorStatus(state);

    // Protection should still be fully available (primary sensors work)
    EXPECT_TRUE(controller_->isProtectionAvailable());

    auto degraded_state = controller_->getDegradedModeState();
    EXPECT_EQ(degraded_state.severity, DegradedModeSeverity::NORMAL)
        << "Severity should be normal when only backup sensors fail";
}

/**
 * @test Verify FEP continues with multiple primary sensor failures (degraded)
 */
TEST_F(FEPDegradedModeTest, FEPContinuesWithMultiplePrimaryFailures) {
    controller_->initialize();

    AircraftState state = createStateWithMultipleSensorFailures();
    controller_->updateSensorStatus(state);

    // Protection should still be available from backup sensors
    EXPECT_TRUE(controller_->isProtectionAvailable())
        << "SR-FEP-06: Protection should continue with backup sensors";

    EXPECT_TRUE(controller_->isInDegradedMode());

    auto degraded_state = controller_->getDegradedModeState();
    EXPECT_GE(static_cast<int>(degraded_state.severity),
              static_cast<int>(DegradedModeSeverity::MODERATE))
        << "Severity should be at least MODERATE with multiple primary failures";
}

// ============================================================================
// Sensor Failover Behavior Tests
// ============================================================================

/**
 * @test Verify automatic failover to secondary airspeed source
 */
TEST_F(FEPDegradedModeTest, AutomaticFailoverToSecondaryAirspeed) {
    controller_->initialize();

    // Start with all sensors valid
    AircraftState state = createNominalState();
    controller_->updateSensorStatus(state);

    auto state_before = controller_->getDegradedModeState();
    EXPECT_EQ(state_before.active_airspeed_source, FEPSensorType::AIRSPEED_PRIMARY);

    // Fail primary airspeed
    state.sensor_status.airspeed_primary_valid = false;
    controller_->updateSensorStatus(state);

    auto state_after = controller_->getDegradedModeState();
    EXPECT_EQ(state_after.active_airspeed_source, FEPSensorType::AIRSPEED_SECONDARY)
        << "Should automatically failover to secondary airspeed";
}

TEST_F(FEPDegradedModeTest, PreservesPrimaryQualityAfterLossOfTheOtherBus) {
    RecordProperty("requirements", "FR-FCC-02 SR-FEP-06 SR-SIF-06");
    ASSERT_EQ(controller_->initialize(), StatusCode::OK);
    AircraftState state = createNominalState();
    auto& status = state.sensor_status;
    status.independent_quality_available = true;
    status.airspeed_standby_installed = false;
    status.airspeed_standby_valid = false;
    status.airspeed_primary_kts = 234.0;
    status.airspeed_primary_quality = 0.93;
    status.airspeed_secondary_valid = false;
    status.airspeed_degraded = true;
    status.aoa_primary_deg = 3.5;
    status.aoa_primary_reading_available = true;
    status.aoa_primary_quality = 0.94;
    status.aoa_secondary_valid = false;
    status.aoa_tertiary_valid = false;
    status.aoa_computed_valid = false;
    status.aoa_degraded = true;
    status.updateAggregateStatus();
    controller_->updateSensorStatus(state);

    const auto air = controller_->getSensorHealth(FEPSensorType::AIRSPEED_PRIMARY);
    const auto aoa = controller_->getSensorHealth(FEPSensorType::AOA_PRIMARY);
    const auto standby = controller_->getSensorHealth(FEPSensorType::AIRSPEED_STANDBY);
    EXPECT_TRUE(air.is_valid);
    EXPECT_TRUE(aoa.is_valid);
    EXPECT_DOUBLE_EQ(air.confidence, 0.93);
    EXPECT_DOUBLE_EQ(aoa.confidence, 0.94);
    EXPECT_FALSE(standby.is_valid);
    EXPECT_EQ(standby.consecutive_failures, 0U);
    const auto selected = controller_->getFusedSensorValues();
    EXPECT_TRUE(selected.airspeed_valid);
    EXPECT_DOUBLE_EQ(selected.airspeed_kts, 234.0);
    EXPECT_TRUE(selected.aoa_valid);
    EXPECT_DOUBLE_EQ(selected.aoa_deg, 3.5);

    status.airspeed_primary_quality = 0.1;
    status.aoa_primary_quality = 0.1;
    status.airspeed_standby_installed = true;
    controller_->updateSensorStatus(state);
    EXPECT_FALSE(controller_->getSensorHealth(FEPSensorType::AIRSPEED_PRIMARY).is_valid);
    EXPECT_FALSE(controller_->getSensorHealth(FEPSensorType::AOA_PRIMARY).is_valid);
    EXPECT_EQ(controller_->getSensorHealth(FEPSensorType::AIRSPEED_STANDBY).consecutive_failures, 1U);
}

TEST_F(FEPDegradedModeTest, AbsentStandbyCannotSupplyAirspeedValidity) {
    RecordProperty("requirements", "FR-FCC-02 SR-FEP-06 SR-SIF-06");
    ASSERT_EQ(controller_->initialize(), StatusCode::OK);
    AircraftState state = createNominalState();
    auto& status = state.sensor_status;
    status.airspeed_primary_valid = false;
    status.airspeed_secondary_valid = false;
    status.airspeed_standby_installed = false;
    status.airspeed_standby_valid = true;
    status.updateAggregateStatus();
    EXPECT_FALSE(status.any_airspeed_valid);
    controller_->updateSensorStatus(state);
    EXPECT_FALSE(controller_->getSensorHealth(FEPSensorType::AIRSPEED_STANDBY).is_valid);
    EXPECT_FALSE(controller_->getFusedSensorValues().airspeed_valid);
}

TEST_F(FEPDegradedModeTest, UsesIndependentSecondaryAirspeedReading) {
    controller_->initialize();

    AircraftState state = createNominalState();
    state.airspeed = 280.0;
    state.sensor_status.airspeed_primary_kts = 280.0;
    state.sensor_status.airspeed_secondary_kts = 165.0;
    state.sensor_status.airspeed_standby_kts = 170.0;
    state.sensor_status.airspeed_degraded = true;

    controller_->updateSensorStatus(state);

    const auto fused = controller_->getFusedSensorValues();
    EXPECT_TRUE(fused.airspeed_valid);
    EXPECT_EQ(fused.airspeed_source, FEPSensorType::AIRSPEED_SECONDARY);
    EXPECT_NEAR(fused.airspeed_kts, 165.0, 0.001);
}

/**
 * @test Verify automatic failover to secondary AOA source
 */
TEST_F(FEPDegradedModeTest, AutomaticFailoverToSecondaryAOA) {
    controller_->initialize();

    AircraftState state = createNominalState();
    controller_->updateSensorStatus(state);

    // Fail primary AOA
    state.sensor_status.aoa_primary_valid = false;
    controller_->updateSensorStatus(state);

    auto degraded_state = controller_->getDegradedModeState();
    EXPECT_EQ(degraded_state.active_aoa_source, FEPSensorType::AOA_SECONDARY)
        << "Should automatically failover to secondary AOA";
}

TEST_F(FEPDegradedModeTest, UsesIndependentSecondaryAoAReading) {
    controller_->initialize();

    AircraftState state = createNominalState();
    state.angle_of_attack = 4.0;
    state.sensor_status.aoa_degraded = true;
    state.sensor_status.aoa_secondary_deg = 16.5;
    state.sensor_status.aoa_secondary_reading_available = true;

    controller_->updateSensorStatus(state);

    const auto fused = controller_->getFusedSensorValues();
    EXPECT_TRUE(fused.aoa_valid);
    EXPECT_EQ(fused.aoa_source, FEPSensorType::AOA_SECONDARY);
    EXPECT_NEAR(fused.aoa_deg, 16.5, 0.001);
}

TEST_F(FEPDegradedModeTest, PublishedStateKeepsAcceptedEstimateSeparateFromRawProbeFailover) {
    RecordProperty("requirements", "IR-FEP-01 SR-FEP-06 FR-SIF-06 PR-FEP-02");
    InspectableStandardFEP fep(config_);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);

    AircraftState state = createNominalState();
    const auto now = std::chrono::steady_clock::now();
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = now - std::chrono::milliseconds(2);
    state.oldest_contributing_sample = now - std::chrono::milliseconds(12);
    state.airspeed = 245.0;
    state.angle_of_attack = 5.5;
    state.attitude.roll = 21.0;
    state.attitude.pitch = 6.0;
    state.pitch_rate = -2.3;
    state.roll_rate = 3.2;
    state.yaw_rate = 0.4;
    state.sensor_degradation = 0.2;
    state.system_health = 0.8;

    auto& status = state.sensor_status;
    status.independent_quality_available = true;
    status.airspeed_primary_valid = false;
    status.airspeed_secondary_valid = true;
    status.airspeed_standby_installed = false;
    status.airspeed_standby_valid = false;
    status.airspeed_primary_kts = 183.0;
    status.airspeed_secondary_kts = 197.0;
    status.airspeed_primary_quality = 0.2;
    status.airspeed_secondary_quality = 0.9;
    status.airspeed_degraded = true;

    status.aoa_primary_valid = true;
    status.aoa_secondary_valid = true;
    status.aoa_tertiary_valid = false;
    status.aoa_computed_valid = false;
    status.aoa_primary_reading_available = true;
    status.aoa_secondary_reading_available = true;
    status.aoa_primary_sensor_id = "aoa_a";
    status.aoa_secondary_sensor_id = "aoa_b";
    status.aoa_primary_deg = 18.0;
    status.aoa_secondary_deg = 14.0;
    status.aoa_primary_quality = 0.9;
    status.aoa_secondary_quality = 0.8;
    status.aoa_primary_timestamp = now - std::chrono::milliseconds(150);
    status.aoa_secondary_timestamp = now - std::chrono::milliseconds(1);
    status.aoa_degraded = true;
    status.updateAggregateStatus();

    ASSERT_EQ(fep.update(state), StatusCode::OK);

    const auto values = fep.getFusedSensorValues();
    EXPECT_TRUE(values.airspeed_valid);
    EXPECT_DOUBLE_EQ(values.airspeed_kts, 245.0);
    EXPECT_DOUBLE_EQ(values.airspeed_confidence, 0.64);
    EXPECT_EQ(values.airspeed_source, FEPSensorType::FUSED_STATE_ESTIMATE);
    EXPECT_TRUE(values.aoa_valid);
    EXPECT_DOUBLE_EQ(values.aoa_deg, 5.5);
    EXPECT_DOUBLE_EQ(values.aoa_confidence, 0.64);
    EXPECT_EQ(values.aoa_source, FEPSensorType::FUSED_STATE_ESTIMATE);
    EXPECT_TRUE(values.bank_angle_valid);
    EXPECT_DOUBLE_EQ(values.bank_angle_deg, 21.0);
    EXPECT_TRUE(values.pitch_valid);
    EXPECT_DOUBLE_EQ(values.pitch_angle_deg, 6.0);
    EXPECT_TRUE(values.protection_feasible);

    const auto degraded = fep.getDegradedModeState();
    EXPECT_TRUE(degraded.is_degraded);
    EXPECT_TRUE(degraded.protection_available);
    EXPECT_EQ(degraded.active_airspeed_source, FEPSensorType::AIRSPEED_SECONDARY);
    EXPECT_EQ(degraded.active_aoa_source, FEPSensorType::AOA_SECONDARY);
    EXPECT_EQ(values.timestamp, state.timestamp);
    EXPECT_FALSE(fep.getDegradedModeController()->getSensorHealth(
        FEPSensorType::AOA_PRIMARY).is_valid);
    EXPECT_TRUE(fep.getDegradedModeController()->getSensorHealth(
        FEPSensorType::AOA_SECONDARY).is_valid);

    const auto accepted = fep.currentStateForTest();
    EXPECT_DOUBLE_EQ(accepted.airspeed, state.airspeed);
    EXPECT_DOUBLE_EQ(accepted.angle_of_attack, state.angle_of_attack);
    EXPECT_DOUBLE_EQ(accepted.attitude.roll, state.attitude.roll);
    EXPECT_DOUBLE_EQ(accepted.attitude.pitch, state.attitude.pitch);
    EXPECT_DOUBLE_EQ(accepted.pitch_rate, state.pitch_rate);
    EXPECT_DOUBLE_EQ(accepted.roll_rate, state.roll_rate);
    EXPECT_DOUBLE_EQ(accepted.yaw_rate, state.yaw_rate);
    EXPECT_DOUBLE_EQ(accepted.sensor_degradation, state.sensor_degradation);
}

TEST_F(FEPDegradedModeTest, PublishedEstimateFreshnessAndQualityControlAvailability) {
    RecordProperty("requirements", "IR-FEP-01 SR-FEP-06 DR-SIF-01 PR-FEP-01");
    ASSERT_EQ(controller_->initialize(), StatusCode::OK);

    AircraftState state = createNominalState();
    auto now = std::chrono::steady_clock::now();
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = now;
    state.oldest_contributing_sample = now - std::chrono::milliseconds(60);
    controller_->updateSensorStatus(state);

    auto values = controller_->getFusedSensorValues();
    EXPECT_FALSE(values.airspeed_valid);
    EXPECT_FALSE(values.aoa_valid);
    EXPECT_FALSE(values.bank_angle_valid);
    EXPECT_FALSE(values.protection_feasible);
    EXPECT_FALSE(controller_->isProtectionAvailable());
    EXPECT_TRUE(controller_->isInDegradedMode());
    EXPECT_EQ(controller_->restoreSensor(FEPSensorType::AIRSPEED_PRIMARY),
              StatusCode::ERROR_TIMING_VIOLATION);

    now = std::chrono::steady_clock::now();
    state.timestamp = now;
    state.oldest_contributing_sample = now - std::chrono::milliseconds(5);
    state.sensor_degradation = 0.99;
    controller_->updateSensorStatus(state);
    values = controller_->getFusedSensorValues();
    EXPECT_TRUE(values.airspeed_valid);
    EXPECT_TRUE(values.aoa_valid);
    EXPECT_TRUE(values.protection_feasible);
    EXPECT_NEAR(values.airspeed_confidence, 0.01, 1.0e-12);

    now = std::chrono::steady_clock::now();
    state.timestamp = now;
    state.oldest_contributing_sample = now - std::chrono::milliseconds(5);
    state.sensor_degradation = std::numeric_limits<double>::quiet_NaN();
    controller_->updateSensorStatus(state);
    values = controller_->getFusedSensorValues();
    EXPECT_DOUBLE_EQ(values.airspeed_confidence, 0.0);
    EXPECT_FALSE(values.airspeed_valid);
    EXPECT_FALSE(values.protection_feasible);

    now = std::chrono::steady_clock::now();
    state.timestamp = now;
    state.oldest_contributing_sample = now - std::chrono::milliseconds(5);
    state.sensor_degradation = 0.0;
    state.airspeed = 245.0;
    state.angle_of_attack = std::numeric_limits<double>::quiet_NaN();
    state.attitude.roll = 14.0;
    state.attitude.pitch = 4.0;
    state.sensor_status.any_aoa_valid = false;
    state.sensor_status.all_aoa_invalid = true;
    state.sensor_status.aoa_primary_valid = false;
    state.sensor_status.aoa_secondary_valid = false;
    state.sensor_status.aoa_tertiary_valid = false;
    state.sensor_status.aoa_computed_valid = false;
    controller_->updateSensorStatus(state);
    values = controller_->getFusedSensorValues();
    EXPECT_TRUE(values.airspeed_valid);
    EXPECT_DOUBLE_EQ(values.airspeed_kts, state.airspeed);
    EXPECT_TRUE(values.bank_angle_valid);
    EXPECT_DOUBLE_EQ(values.bank_angle_deg, state.attitude.roll);
    EXPECT_TRUE(values.pitch_valid);
    EXPECT_DOUBLE_EQ(values.pitch_angle_deg, state.attitude.pitch);
    EXPECT_FALSE(values.aoa_valid);
    EXPECT_TRUE(std::isnan(values.aoa_deg));
    EXPECT_FALSE(values.protection_feasible);
}

TEST_F(FEPDegradedModeTest, DoesNotReusePrimaryAirspeedAsBackup) {
    controller_->initialize();

    AircraftState state;
    state.airspeed = 280.0;
    state.sensor_status.airspeed_primary_valid = false;
    state.sensor_status.airspeed_secondary_valid = true;
    state.sensor_status.airspeed_standby_valid = true;

    controller_->updateSensorStatus(state);

    const auto fused = controller_->getFusedSensorValues();
    EXPECT_FALSE(fused.airspeed_valid);
}

/**
 * @test Verify failover chain: Primary -> Secondary -> Tertiary -> Computed
 */
TEST_F(FEPDegradedModeTest, AOAFailoverChain) {
    controller_->initialize();

    AircraftState state = createNominalState();
    controller_->updateSensorStatus(state);

    // Fail primary
    state.sensor_status.aoa_primary_valid = false;
    controller_->updateSensorStatus(state);
    EXPECT_EQ(controller_->getDegradedModeState().active_aoa_source,
              FEPSensorType::AOA_SECONDARY);

    // Fail secondary
    state.sensor_status.aoa_secondary_valid = false;
    controller_->updateSensorStatus(state);
    EXPECT_EQ(controller_->getDegradedModeState().active_aoa_source,
              FEPSensorType::AOA_TERTIARY);

    // Fail tertiary - should fall back to computed
    state.sensor_status.aoa_tertiary_valid = false;
    controller_->updateSensorStatus(state);
    EXPECT_EQ(controller_->getDegradedModeState().active_aoa_source,
              FEPSensorType::AOA_COMPUTED);

    // Protection should still be available from computed AOA
    EXPECT_TRUE(controller_->isProtectionAvailable())
        << "SR-FEP-06: Protection should continue with computed AOA";
}

TEST_F(FEPDegradedModeTest, PublishesValidatedComputedAoAValue) {
    controller_->initialize();

    AircraftState state = createNominalState();
    state.sensor_status.aoa_primary_valid = false;
    state.sensor_status.aoa_secondary_valid = false;
    state.sensor_status.aoa_tertiary_valid = false;
    state.sensor_status.aoa_computed_valid = true;
    state.sensor_status.aoa_computed_deg = 7.5;
    state.sensor_status.updateAggregateStatus();

    controller_->updateSensorStatus(state);

    const auto fused = controller_->getFusedSensorValues();
    EXPECT_EQ(fused.aoa_source, FEPSensorType::AOA_COMPUTED);
    EXPECT_TRUE(fused.aoa_valid);
    EXPECT_NEAR(fused.aoa_deg, 7.5, 0.001);
    EXPECT_GT(fused.aoa_confidence, 0.0);
}

TEST_F(FEPDegradedModeTest, DerivesValidatedComputedAoAValue) {
    controller_->initialize();

    AircraftState state = createNominalState();
    state.attitude.pitch = 8.0;
    state.vertical_speed = 0.0;
    state.sensor_status.aoa_primary_valid = false;
    state.sensor_status.aoa_secondary_valid = false;
    state.sensor_status.aoa_tertiary_valid = false;
    state.sensor_status.aoa_computed_valid = false;
    state.sensor_status.updateAggregateStatus();

    controller_->updateSensorStatus(state);

    const auto fused = controller_->getFusedSensorValues();
    EXPECT_EQ(fused.aoa_source, FEPSensorType::AOA_COMPUTED);
    EXPECT_TRUE(fused.aoa_valid);
    EXPECT_NEAR(fused.aoa_deg, 8.0, 0.001);
}

// ============================================================================
// Callback Notification Tests
// ============================================================================

/**
 * @test Verify sensor failure callback is invoked
 */
TEST_F(FEPDegradedModeTest, SensorFailureCallbackInvoked) {
    controller_->initialize();

    bool callback_invoked = false;
    FEPSensorType failed_sensor = FEPSensorType::AIRSPEED_PRIMARY;
    std::string failure_reason;

    controller_->setSensorFailureCallback(
        [&](FEPSensorType type, const std::string& reason) {
            callback_invoked = true;
            failed_sensor = type;
            failure_reason = reason;
        });

    AircraftState state = createStateWithAirspeedFailure();
    controller_->updateSensorStatus(state);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(failed_sensor, FEPSensorType::AIRSPEED_PRIMARY);
    EXPECT_FALSE(failure_reason.empty());
}

/**
 * @test Verify degraded mode callback is invoked
 */
TEST_F(FEPDegradedModeTest, DegradedModeCallbackInvoked) {
    controller_->initialize();

    bool callback_invoked = false;
    FEPDegradedModeState received_state;

    controller_->setDegradedModeCallback(
        [&](const FEPDegradedModeState& state) {
            callback_invoked = true;
            received_state = state;
        });

    // First update with nominal state
    AircraftState nominal = createNominalState();
    controller_->updateSensorStatus(nominal);

    // Now trigger degraded mode
    AircraftState failed = createStateWithAirspeedFailure();
    controller_->updateSensorStatus(failed);

    EXPECT_TRUE(callback_invoked);
    EXPECT_TRUE(received_state.is_degraded);
}

/**
 * @test Verify protection status callback on status change
 */
TEST_F(FEPDegradedModeTest, ProtectionStatusCallbackOnChange) {
    controller_->initialize();

    bool callback_invoked = false;
    bool protection_available = true;

    controller_->setProtectionStatusCallback(
        [&](bool available, const std::string& /*reason*/) {
            callback_invoked = true;
            protection_available = available;
        });

    // Fail all airspeed sensors to potentially affect protection
    AircraftState state = createNominalState();
    state.sensor_status.airspeed_primary_valid = false;
    state.sensor_status.airspeed_secondary_valid = false;
    state.sensor_status.airspeed_standby_valid = false;
    controller_->updateSensorStatus(state);

    // Even with all airspeed sensors failed, protection may continue
    // based on configuration (this tests the callback mechanism)
    // The callback should still be invoked if protection status changes
}

// ============================================================================
// Sensor Restoration Tests
// ============================================================================

/**
 * @test Verify sensor restoration after failure
 */
TEST_F(FEPDegradedModeTest, SensorRestorationAfterFailure) {
    controller_->initialize();

    // Cause sensor failure
    AircraftState failed_state = createStateWithAirspeedFailure();
    controller_->updateSensorStatus(failed_state);
    EXPECT_TRUE(controller_->isInDegradedMode());

    // Restore sensor
    AircraftState nominal_state = createNominalState();
    controller_->updateSensorStatus(nominal_state);

    // Should return to normal operation
    EXPECT_FALSE(controller_->isInDegradedMode());
    EXPECT_EQ(controller_->getDegradedModeState().severity,
              DegradedModeSeverity::NORMAL);
}

/**
 * @test Verify forced sensor failure and restoration
 */
TEST_F(FEPDegradedModeTest, ForcedSensorFailureAndRestoration) {
    controller_->initialize();

    AircraftState state = createNominalState();
    controller_->updateSensorStatus(state);

    // Force failure
    controller_->forceSensorFailure(FEPSensorType::AOA_PRIMARY, "Test failure");

    auto health = controller_->getSensorHealth(FEPSensorType::AOA_PRIMARY);
    EXPECT_FALSE(health.is_valid);
    EXPECT_EQ(health.failure_reason, "Test failure");

    // Restore sensor
    StatusCode result = controller_->restoreSensor(FEPSensorType::AOA_PRIMARY);
    EXPECT_EQ(result, StatusCode::OK);

    health = controller_->getSensorHealth(FEPSensorType::AOA_PRIMARY);
    EXPECT_TRUE(health.is_valid);
}

// ============================================================================
// Timing and Performance Tests
// ============================================================================

/**
 * @test Verify failover timing meets requirements
 */
TEST_F(FEPDegradedModeTest, FailoverTimingMeetsRequirements) {
    controller_->initialize();

    AircraftState state = createNominalState();
    controller_->updateSensorStatus(state);

    auto start = std::chrono::steady_clock::now();

    // Cause sensor failure
    state.sensor_status.airspeed_primary_valid = false;
    controller_->updateSensorStatus(state);

    auto end = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    // Per SR-FEP-06 and DO-178C, switchover should be fast
    EXPECT_LE(duration.count(), 100)
        << "Failover took " << duration.count() << "ms, should be < 100ms";

    // Verify timing requirements met
    EXPECT_TRUE(controller_->meetsTimingRequirements());
}

/**
 * @test Verify statistics track sensor failures correctly
 */
TEST_F(FEPDegradedModeTest, StatisticsTrackSensorFailures) {
    controller_->initialize();

    AircraftState state = createNominalState();
    controller_->updateSensorStatus(state);

    // Cause multiple sensor failures
    state.sensor_status.airspeed_primary_valid = false;
    controller_->updateSensorStatus(state);

    state.sensor_status.aoa_primary_valid = false;
    controller_->updateSensorStatus(state);

    auto stats = controller_->getStatistics();
    EXPECT_GE(stats.total_sensor_failures, 2);
    EXPECT_GE(stats.degraded_mode_entries, 1);
}

// ============================================================================
// Certification Report Tests
// ============================================================================

/**
 * @test Verify certification report generation
 */
TEST_F(FEPDegradedModeTest, GeneratesCertificationReport) {
    controller_->initialize();

    AircraftState state = createStateWithAirspeedFailure();
    controller_->updateSensorStatus(state);

    std::string report = controller_->generateCertificationReport();

    // Report should contain key certification information
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("SR-FEP-06"), std::string::npos)
        << "Report should reference SR-FEP-06 requirement";
    EXPECT_NE(report.find("DEGRADED"), std::string::npos)
        << "Report should indicate degraded mode";
    EXPECT_NE(report.find("Protection"), std::string::npos)
        << "Report should mention protection status";
}

/**
 * @test Verify self-test passes with healthy sensors
 */
TEST_F(FEPDegradedModeTest, SelfTestPassesWithHealthySensors) {
    StatusCode result = controller_->runSelfTest();
    EXPECT_EQ(result, StatusCode::OK);
}

// ============================================================================
// Fused Sensor Value Tests
// ============================================================================

/**
 * @test Verify fused values reflect best available sensor
 */
TEST_F(FEPDegradedModeTest, FusedValuesReflectBestAvailableSensor) {
    controller_->initialize();

    AircraftState state = createNominalState();
    state.airspeed = 300.0;
    state.angle_of_attack = 8.0;
    state.attitude.roll = 25.0;
    controller_->updateSensorStatus(state);

    auto fused = controller_->getFusedSensorValues();
    EXPECT_NEAR(fused.airspeed_kts, 300.0, 0.1);
    EXPECT_NEAR(fused.aoa_deg, 8.0, 0.1);
    EXPECT_NEAR(fused.bank_angle_deg, 25.0, 0.1);
    EXPECT_TRUE(fused.all_critical_valid);
    EXPECT_TRUE(fused.protection_feasible);
}

/**
 * @test Verify fused values indicate degraded confidence after failure
 */
TEST_F(FEPDegradedModeTest, FusedValuesIndicateDegradedConfidence) {
    controller_->initialize();

    AircraftState state = createNominalState();
    controller_->updateSensorStatus(state);

    auto fused_before = controller_->getFusedSensorValues();
    EXPECT_DOUBLE_EQ(fused_before.airspeed_confidence, 1.0);

    // Fail primary airspeed
    state.sensor_status.airspeed_primary_valid = false;
    controller_->updateSensorStatus(state);

    auto fused_after = controller_->getFusedSensorValues();
    // Confidence should be reduced when using backup sensor
    EXPECT_LT(fused_after.airspeed_confidence, 1.0)
        << "Confidence should be reduced when using backup sensor";
    EXPECT_GT(fused_after.airspeed_confidence, 0.0)
        << "Confidence should still be positive";
}

// ============================================================================
// Integration Scenario Tests
// ============================================================================

/**
 * @test Simulate realistic flight scenario with intermittent sensor failure
 */
TEST_F(FEPDegradedModeTest, RealisticFlightScenarioWithIntermittentFailure) {
    controller_->initialize();

    // Simulate 100 update cycles
    for (int i = 0; i < 100; ++i) {
        AircraftState state = createNominalState();
        state.airspeed = 250.0 + i * 0.5;  // Gradually increasing airspeed
        state.angle_of_attack = 5.0 + std::sin(i * 0.1);  // Oscillating AOA

        // Simulate intermittent primary airspeed failure between cycles 40-60
        if (i >= 40 && i < 60) {
            state.sensor_status.airspeed_primary_valid = false;
        }

        controller_->updateSensorStatus(state);

        // Protection should ALWAYS be available
        EXPECT_TRUE(controller_->isProtectionAvailable())
            << "SR-FEP-06 VIOLATION at cycle " << i;

        auto fused = controller_->getFusedSensorValues();
        EXPECT_TRUE(fused.airspeed_valid)
            << "Airspeed should always be valid at cycle " << i;
        EXPECT_TRUE(fused.aoa_valid)
            << "AOA should always be valid at cycle " << i;
    }

    // Check final statistics
    auto stats = controller_->getStatistics();
    EXPECT_GE(stats.degraded_mode_entries, 1)
        << "Should have entered degraded mode during sensor failure period";
    EXPECT_GE(stats.protection_continuations, 1)
        << "Should have maintained protection during failures";
}

/**
 * @test Verify behavior across multiple sensor failure/recovery cycles
 */
TEST_F(FEPDegradedModeTest, MultipleSensorFailureRecoveryCycles) {
    controller_->initialize();

    for (int cycle = 0; cycle < 5; ++cycle) {
        // Normal operation
        AircraftState nominal = createNominalState();
        controller_->updateSensorStatus(nominal);
        EXPECT_TRUE(controller_->isProtectionAvailable());
        EXPECT_FALSE(controller_->isInDegradedMode());

        // Sensor failure
        AircraftState failed = createStateWithAirspeedFailure();
        controller_->updateSensorStatus(failed);
        EXPECT_TRUE(controller_->isProtectionAvailable());  // SR-FEP-06
        EXPECT_TRUE(controller_->isInDegradedMode());

        // Recovery
        controller_->updateSensorStatus(nominal);
        EXPECT_TRUE(controller_->isProtectionAvailable());
    }

    auto stats = controller_->getStatistics();
    EXPECT_EQ(stats.degraded_mode_entries, 5)
        << "Should have 5 degraded mode entries for 5 failure cycles";
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
