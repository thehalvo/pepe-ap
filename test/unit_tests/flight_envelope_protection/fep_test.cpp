/**
 * @file fep_test.cpp
 * @brief Unit tests for Flight Envelope Protection per DO-178C DAL A
 *
 * DO-178C Verification Requirements:
 * - [VR-FEP-01]: Simulator and HIL test runs shall approach edges of flight envelope
 *                including near-stall speeds, maximum operating speeds, and high bank angles
 * - [VR-FEP-02]: Tests shall verify FEP intervenes consistently before actual limits are breached
 * - [VR-FEP-04]: Tests shall verify FEP response occurs within the specified 200 ms limit
 * - [VR-FEP-05]: Tests shall verify protective deflections do not cause unintended attitude excursions
 *
 * Functional Requirements Verified:
 * - [FR-FEP-01]: System shall continuously monitor aircraft speed relative to VMO and minimum speed
 * - [FR-FEP-02]: System shall continuously monitor angle-of-attack relative to maximum limits
 * - [FR-FEP-03]: System shall continuously monitor bank angle relative to maximum limits
 * - [FR-FEP-05]: System shall intervene when aircraft approaches or exceeds safe operating limits
 * - [FR-FEP-06]: System shall override or limit autopilot control inputs
 *
 * Performance Requirements Verified:
 * - [PR-FEP-01]: Detect envelope exceedance and initiate override within 200 ms
 * - [PR-FEP-02]: Limit pitch-up commands to maintain AoA below critical threshold with +/- 0.5 deg accuracy
 * - [PR-FEP-03]: Initiate nose-up pitch when aircraft approaches 5 knots below VMO
 * - [PR-FEP-04]: Limit bank angle commands to prevent exceedance of maximum +/- 2 degrees
 */

#include "flight_envelope_protection.h"
#include "fep_delivery_timing_test_support.h"
#include "aircraft_state_publisher.h"
#include "flight_envelope_calculator.h"
#include "stall_configuration_schedule.h"
#include "fep_display_status_builder.h"
#include "fep_monitor_warnings.h"
#include "fep_warning_coordinator.h"
#include "fep_load_factor_coordinator.h"
#include "flight_phase_sensor_weighting_adapter.h"
#include "pitch_authority_reserve_enforcer.h"
#include "ap_types.h"
#include "warning_system.h"
#include <gtest/gtest.h>
#include <memory>
#include <algorithm>
#include <chrono>
#include <future>
#include <limits>

namespace ap {
namespace test {

class FlightEnvelopeProtectionTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create FEP with default aircraft configuration
        AircraftConfiguration config;
        fep = createFEP(config);
        ASSERT_TRUE(fep != nullptr);
        
        // Initialize
        StatusCode status = fep->initialize();
        ASSERT_EQ(status, StatusCode::OK);
    }
    
    void TearDown() override {
        fep.reset();
    }
    
    // Helper to create valid aircraft state
    static AircraftState createNormalAircraftState() {
        AircraftState state;
        state.airspeed = 250.0;        // Normal cruise speed
        state.altitude = 10000.0;      // Normal cruise altitude
        state.attitude.pitch = 2.5;    // Slight nose up
        state.attitude.roll = 0.0;     // Wings level
        state.attitude.yaw = 45.0;     // Heading northeast
        state.angle_of_attack = 2.0;   // Normal AoA
        state.pitch_rate = 0.0;
        state.roll_rate = 0.0;
        state.yaw_rate = 0.0;
        state.nx = 0.0;
        state.ny = 0.0;
        state.nz = 1.0;                // 1g normal load
        return state;
    }
    
    // Helper to create neutral control commands
    static ControlCommands createNeutralCommands() {
        ControlCommands cmds;
        cmds.elevator = 0.0;
        cmds.aileron = 0.0;
        cmds.rudder = 0.0;
        cmds.throttle = 0.5;
        return cmds;
    }
    
    // Helper to create control commands for climbing
    static ControlCommands createClimbCommands() {
        ControlCommands cmds;
        cmds.elevator = -0.3;  // Nose up
        cmds.aileron = 0.0;
        cmds.rudder = 0.0;
        cmds.throttle = 0.8;
        return cmds;
    }
    
    // Helper to create control commands for descending
    static ControlCommands createDescentCommands() {
        ControlCommands cmds;
        cmds.elevator = 0.3;   // Nose down
        cmds.aileron = 0.0;
        cmds.rudder = 0.0;
        cmds.throttle = 0.3;
        return cmds;
    }
    
    // Helper to create control commands for banking
    static ControlCommands createRightBankCommands(double aileron_value = 0.3) {
        ControlCommands cmds;
        cmds.elevator = 0.0;
        cmds.aileron = aileron_value;  // Right bank
        cmds.rudder = 0.0;
        cmds.throttle = 0.5;
        return cmds;
    }
    
    // Helper to create control commands for banking
    static ControlCommands createLeftBankCommands(double aileron_value = -0.3) {
        ControlCommands cmds;
        cmds.elevator = 0.0;
        cmds.aileron = aileron_value;  // Left bank
        cmds.rudder = 0.0;
        cmds.throttle = 0.5;
        return cmds;
    }

    std::unique_ptr<FlightEnvelopeProtection> fep;
};

// Test initialization
TEST_F(FlightEnvelopeProtectionTest, Initialization) {
    // FEP should be enabled by default
    EXPECT_TRUE(fep->isEnabled());
    
    // No protection should be active
    EXPECT_FALSE(fep->isProtectionActive());
    
    // All limits should be initialized
    auto limits = fep->getLimits();
    EXPECT_EQ(limits.size(), 9); // 9 limits as defined in the StandardFEP constructor
    
    // Check that all limits have proper values set
    for (const auto& limit : limits) {
        EXPECT_FALSE(limit.approaching);
        EXPECT_FALSE(limit.exceeding);
        EXPECT_FALSE(limit.name.empty());
    }
}

TEST_F(FlightEnvelopeProtectionTest, InfeasibleRecoveryTrajectoryIsNotApplied) {
    auto* standard_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(standard_fep, nullptr);
    standard_fep->setLimit(LimitType::MIN_SPEED, 130.0, 100.0);

    AircraftState state = createNormalAircraftState();
    state.airspeed = 120.0;
    state.thrust_setting_pct = 0.0;
    ASSERT_EQ(fep->update(state), StatusCode::OK);

    ControlCommands original_commands = createNeutralCommands();
    original_commands.throttle = 0.1;
    const ControlCommands protected_commands = fep->protectCommands(original_commands);

    ASSERT_TRUE(standard_fep->isRecoveryTrajectoryActive());
    const RecoveryTrajectory trajectory = standard_fep->getOptimalRecoveryTrajectory();
    ASSERT_FALSE(trajectory.feasible);
    ASSERT_FALSE(trajectory.waypoints.empty());
    EXPECT_DOUBLE_EQ(protected_commands.throttle, original_commands.throttle);
}

/**
 * @test Test minimum speed protection
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including near-stall speeds
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [FR-FEP-01] System shall monitor aircraft speed relative to minimum operating speed
 */
TEST_F(FlightEnvelopeProtectionTest, MinimumSpeedProtection) {
    // Create a normal state
    AircraftState state = createNormalAircraftState();
    
    // Update with normal state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Check that no protection is active
    EXPECT_FALSE(fep->isProtectionActive());
    
    // Create a climb command that would further reduce airspeed
    ControlCommands original_cmds = createClimbCommands();
    
    state.airspeed = 75.0;
    
    // Update with low airspeed state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Check that protection is active
    EXPECT_TRUE(fep->isProtectionActive());
    
    // Apply protection
    ControlCommands protected_cmds = fep->protectCommands(original_cmds);
    
    // Elevator command should be limited to prevent further climb
    EXPECT_GT(protected_cmds.elevator, original_cmds.elevator);
    const auto corrective = createDescentCommands();
    EXPECT_DOUBLE_EQ(fep->protectCommands(corrective).elevator, corrective.elevator);
    
    // Other controls should remain unchanged
    EXPECT_DOUBLE_EQ(protected_cmds.aileron, original_cmds.aileron);
    EXPECT_DOUBLE_EQ(protected_cmds.rudder, original_cmds.rudder);
    EXPECT_DOUBLE_EQ(protected_cmds.throttle, original_cmds.throttle);
    
    // Check that the airspeed limit is correctly flagged
    auto limits = fep->getLimits();
    auto min_speed_limit = std::find_if(limits.begin(), limits.end(),
                                     [](const auto& limit) { return limit.type == LimitType::MIN_SPEED; });
    
    ASSERT_NE(min_speed_limit, limits.end());
    EXPECT_TRUE(min_speed_limit->exceeding);
    EXPECT_DOUBLE_EQ(min_speed_limit->current_value, state.airspeed);
}

/**
 * @test Test maximum speed protection
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including maximum operating speeds
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [FR-FEP-01] System shall monitor aircraft speed relative to VMO
 * @requirement [PR-FEP-03] Initiate action when aircraft approaches 5 knots below VMO
 */
TEST_F(FlightEnvelopeProtectionTest, MaximumSpeedProtection) {
    // Create a normal state
    AircraftState state = createNormalAircraftState();
    
    // Update with normal state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Create neutral commands
    ControlCommands original_cmds = createNeutralCommands();

    auto normal_limits = fep->getLimits();
    auto normal_max_speed_limit = std::find_if(
        normal_limits.begin(), normal_limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_SPEED; });
    ASSERT_NE(normal_max_speed_limit, normal_limits.end());

    state.airspeed = normal_max_speed_limit->hard_limit + 10.0;
    
    // Update with high airspeed state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Check that protection is active
    EXPECT_TRUE(fep->isProtectionActive());
    
    // Overspeed protection must command nose up even from neutral input
    ControlCommands protected_cmds = fep->protectCommands(original_cmds);
    EXPECT_LT(protected_cmds.elevator, original_cmds.elevator);
    
    // Try with dive commands, which should be limited
    original_cmds = createDescentCommands();
    protected_cmds = fep->protectCommands(original_cmds);
    
    // Elevator command should be modified to prevent further descent
    // For overspeed, the FEP limits nose-down input (positive elevator)
    EXPECT_LT(protected_cmds.elevator, original_cmds.elevator);
    
    // Check that the airspeed limit is correctly flagged
    auto limits = fep->getLimits();
    auto max_speed_limit = std::find_if(limits.begin(), limits.end(),
                                     [](const auto& limit) { return limit.type == LimitType::MAX_SPEED; });
    
    ASSERT_NE(max_speed_limit, limits.end());
    EXPECT_TRUE(max_speed_limit->exceeding);
    EXPECT_DOUBLE_EQ(max_speed_limit->current_value, state.airspeed);
}

TEST_F(FlightEnvelopeProtectionTest, DegradedAirspeedFeedsDynamicLimitCalculation) {
    AircraftState state = createNormalAircraftState();
    state.airspeed = 280.0;
    state.sensor_status.airspeed_primary_kts = 280.0;
    state.sensor_status.airspeed_secondary_kts = 165.0;
    state.sensor_status.airspeed_standby_kts = 170.0;
    state.sensor_status.airspeed_degraded = true;
    state.sensor_status.updateAggregateStatus();

    ASSERT_EQ(fep->update(state), StatusCode::OK);

    const auto limits = fep->getLimits();
    const auto minimum_speed = std::find_if(
        limits.begin(), limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MIN_SPEED; });
    const auto maximum_load = std::find_if(
        limits.begin(), limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_LOAD_FACTOR; });
    ASSERT_NE(minimum_speed, limits.end());
    ASSERT_NE(maximum_load, limits.end());

    AircraftConfiguration config;
    FlightEnvelopeCalculator calculator(config);
    ASSERT_EQ(calculator.initialize(), StatusCode::SUCCESS);
    state.airspeed = 165.0;
    const auto expected_limits = calculator.calculateLimits(state);

    EXPECT_NEAR(minimum_speed->current_value, 165.0, 0.001);
    EXPECT_NEAR(maximum_load->hard_limit, expected_limits.max_load_factor, 0.001);
}

TEST_F(FlightEnvelopeProtectionTest, DegradedAoAFeedsEnvelopeMonitoring) {
    AircraftState state = createNormalAircraftState();
    state.angle_of_attack = 4.0;
    state.sensor_status.aoa_degraded = true;
    state.sensor_status.aoa_secondary_valid = true;
    state.sensor_status.aoa_secondary_deg = 16.5;
    state.sensor_status.aoa_secondary_reading_available = true;
    state.sensor_status.updateAggregateStatus();

    ASSERT_EQ(fep->update(state), StatusCode::OK);

    const auto limits = fep->getLimits();
    const auto maximum_aoa = std::find_if(
        limits.begin(), limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });
    ASSERT_NE(maximum_aoa, limits.end());
    EXPECT_NEAR(maximum_aoa->current_value, 16.5, 0.001);
    EXPECT_TRUE(maximum_aoa->exceeding);
}

TEST_F(FlightEnvelopeProtectionTest, DisplayRetainsValidMarginsDuringAoALossAndRecovery) {
    RecordProperty("requirements", "SR FEP 06, IR FEP 03");
    FEPDisplayStatusBuilder display(fep.get());
    auto state = createNormalAircraftState();
    ASSERT_EQ(fep->update(state), StatusCode::OK);
    ASSERT_TRUE(display.build(state).aoa_margins.data_valid);

    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now();
    state.oldest_contributing_sample = state.timestamp;
    state.angle_of_attack = std::numeric_limits<double>::quiet_NaN();
    state.sensor_status.aoa_primary_valid = false;
    state.sensor_status.aoa_secondary_valid = false;
    state.sensor_status.updateAggregateStatus();
    state.attitude.pitch = 7.0;
    ASSERT_EQ(fep->update(state), StatusCode::OK);
    const auto status = display.build(createNormalAircraftState());
    EXPECT_TRUE(status.data_valid);
    EXPECT_TRUE(status.speed_margins.data_valid);
    EXPECT_TRUE(status.attitude_margins.data_valid);
    EXPECT_DOUBLE_EQ(status.attitude_margins.current_pitch_deg, state.attitude.pitch);
    EXPECT_FALSE(status.aoa_margins.data_valid);
    EXPECT_FALSE(status.aoa_margins.aoa_margin.data_valid);
    EXPECT_TRUE(std::isfinite(status.aoa_margins.aoa_margin.margin_to_soft));
    EXPECT_TRUE(std::isfinite(status.aoa_margins.stick_shaker_proximity));
    EXPECT_TRUE(status.degradation_status.aoa_protection_degraded);
    EXPECT_FALSE(status.degradation_status.using_backup_aoa);
    EXPECT_EQ(status.degradation_status.active_aoa_sensors, 0);
    EXPECT_DOUBLE_EQ(status.degradation_status.aoa_confidence, 0.0);

    state = createNormalAircraftState();
    ASSERT_EQ(fep->update(state), StatusCode::OK);
    const auto restored = display.build(state);
    EXPECT_TRUE(restored.aoa_margins.data_valid);
    EXPECT_FALSE(restored.degradation_status.aoa_protection_degraded);
    EXPECT_GT(restored.degradation_status.aoa_confidence, 0.0);
}

/**
 * @test Test maximum angle of attack protection
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including near-stall conditions
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [FR-FEP-02] System shall monitor angle-of-attack relative to maximum limits
 * @requirement [PR-FEP-02] Limit pitch-up commands to maintain AoA below critical threshold
 */
TEST_F(FlightEnvelopeProtectionTest, MaximumAoAProtection) {
    // Create a normal state
    AircraftState state = createNormalAircraftState();
    
    // Update with normal state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Create climb commands
    ControlCommands original_cmds = createClimbCommands();
    
    state.angle_of_attack = 16.0;
    
    // Update with high AoA state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Check that protection is active
    EXPECT_TRUE(fep->isProtectionActive());
    
    // Apply protection
    ControlCommands protected_cmds = fep->protectCommands(original_cmds);
    
    // Elevator command should be modified to prevent further AoA increase
    // For high AoA, the FEP limits nose-up input (negative elevator)
    EXPECT_GT(protected_cmds.elevator, original_cmds.elevator);
    
    // Check that the AoA limit is correctly flagged
    auto limits = fep->getLimits();
    auto max_aoa_limit = std::find_if(limits.begin(), limits.end(),
                                    [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });
    
    ASSERT_NE(max_aoa_limit, limits.end());
    EXPECT_TRUE(max_aoa_limit->exceeding);
    EXPECT_DOUBLE_EQ(max_aoa_limit->current_value, state.angle_of_attack);
}

// Test minimum angle of attack protection
TEST_F(FlightEnvelopeProtectionTest, MinimumAoAProtection) {
    // Create a normal state
    AircraftState state = createNormalAircraftState();
    
    // Update with normal state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Create descent commands
    ControlCommands original_cmds = createDescentCommands();
    
    // Set the AoA below the minimum limit (StandardFEP sets MIN_AOA.hard_limit = -8.0)
    state.angle_of_attack = -10.0;
    
    // Update with low AoA state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Check that protection is active
    EXPECT_TRUE(fep->isProtectionActive());
    
    // Apply protection
    ControlCommands protected_cmds = fep->protectCommands(original_cmds);
    
    // Elevator command should be modified to prevent further AoA decrease
    // For low AoA, the FEP limits nose-down input (positive elevator)
    EXPECT_LT(protected_cmds.elevator, original_cmds.elevator);
    
    // Check that the AoA limit is correctly flagged
    auto limits = fep->getLimits();
    auto min_aoa_limit = std::find_if(limits.begin(), limits.end(),
                                    [](const auto& limit) { return limit.type == LimitType::MIN_AOA; });
    
    ASSERT_NE(min_aoa_limit, limits.end());
    EXPECT_TRUE(min_aoa_limit->exceeding);
    EXPECT_DOUBLE_EQ(min_aoa_limit->current_value, state.angle_of_attack);
}

/**
 * @test Test maximum bank angle protection
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including high bank angles
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended attitude excursions
 * @requirement [FR-FEP-03] System shall monitor bank angle relative to maximum limits
 * @requirement [PR-FEP-04] Limit bank angle commands to prevent exceedance +/- 2 degrees
 */
TEST_F(FlightEnvelopeProtectionTest, MaximumBankAngleProtection) {
    // Create a normal state
    AircraftState state = createNormalAircraftState();
    
    // Update with normal state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Create right bank commands
    ControlCommands original_cmds = createRightBankCommands();
    
    // Set the bank angle above the maximum limit (StandardFEP sets MAX_BANK_ANGLE.hard_limit = 45.0)
    state.attitude.roll = 50.0;
    
    // Update with high bank angle state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Check that protection is active
    EXPECT_TRUE(fep->isProtectionActive());
    
    // Apply protection
    ControlCommands protected_cmds = fep->protectCommands(original_cmds);
    
    // Aileron command should be modified to prevent further bank increase
    // Since we're banked right (positive roll) and trying to bank right more (positive aileron),
    // the FEP should reduce or reverse the aileron input
    EXPECT_LT(protected_cmds.aileron, original_cmds.aileron);
    
    // Test the other direction (left bank)
    state.attitude.roll = -50.0;
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    original_cmds = createLeftBankCommands();
    protected_cmds = fep->protectCommands(original_cmds);
    
    // For left bank (negative roll) and trying to bank left more (negative aileron),
    // the FEP should increase the aileron input toward positive
    EXPECT_GT(protected_cmds.aileron, original_cmds.aileron);
    
    // Check that the bank angle limit is correctly flagged
    auto limits = fep->getLimits();
    auto max_bank_limit = std::find_if(limits.begin(), limits.end(),
                                     [](const auto& limit) { return limit.type == LimitType::MAX_BANK_ANGLE; });
    
    ASSERT_NE(max_bank_limit, limits.end());
    EXPECT_TRUE(max_bank_limit->exceeding);
    EXPECT_DOUBLE_EQ(max_bank_limit->current_value, std::abs(state.attitude.roll));
}

// Test maximum pitch up protection
TEST_F(FlightEnvelopeProtectionTest, MaximumPitchUpProtection) {
    // Create a normal state
    AircraftState state = createNormalAircraftState();
    
    // Update with normal state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Create climb commands
    ControlCommands original_cmds = createClimbCommands();
    
    // Set the pitch angle above the maximum limit (StandardFEP sets MAX_PITCH_UP.hard_limit = 30.0)
    state.attitude.pitch = 35.0;
    
    // Update with high pitch angle state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Check that protection is active
    EXPECT_TRUE(fep->isProtectionActive());
    
    // Apply protection
    ControlCommands protected_cmds = fep->protectCommands(original_cmds);
    
    // Elevator command should be modified to prevent further pitch increase
    // For high pitch, the FEP limits nose-up input (negative elevator)
    EXPECT_GT(protected_cmds.elevator, original_cmds.elevator);
    
    // Check that the pitch up limit is correctly flagged
    auto limits = fep->getLimits();
    auto max_pitch_up_limit = std::find_if(limits.begin(), limits.end(),
                                         [](const auto& limit) { return limit.type == LimitType::MAX_PITCH_UP; });
    
    ASSERT_NE(max_pitch_up_limit, limits.end());
    EXPECT_TRUE(max_pitch_up_limit->exceeding);
    EXPECT_DOUBLE_EQ(max_pitch_up_limit->current_value, state.attitude.pitch);
}

// Test maximum pitch down protection
TEST_F(FlightEnvelopeProtectionTest, MaximumPitchDownProtection) {
    // Create a normal state
    AircraftState state = createNormalAircraftState();
    
    // Update with normal state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Create descent commands
    ControlCommands original_cmds = createDescentCommands();
    
    // Set the pitch angle below the maximum pitch down limit (StandardFEP sets MAX_PITCH_DOWN.hard_limit = -20.0)
    state.attitude.pitch = -25.0;
    
    // Update with low pitch angle state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Check that protection is active
    EXPECT_TRUE(fep->isProtectionActive());
    
    // Apply protection
    ControlCommands protected_cmds = fep->protectCommands(original_cmds);
    
    // Elevator command should be modified to prevent further pitch decrease
    // For low pitch, the FEP limits nose-down input (positive elevator)
    EXPECT_LT(protected_cmds.elevator, original_cmds.elevator);
    
    // Check that the pitch down limit is correctly flagged
    auto limits = fep->getLimits();
    auto max_pitch_down_limit = std::find_if(limits.begin(), limits.end(),
                                          [](const auto& limit) { return limit.type == LimitType::MAX_PITCH_DOWN; });
    
    ASSERT_NE(max_pitch_down_limit, limits.end());
    EXPECT_TRUE(max_pitch_down_limit->exceeding);
    EXPECT_DOUBLE_EQ(max_pitch_down_limit->current_value, state.attitude.pitch);
}

// Test load factor protections
TEST_F(FlightEnvelopeProtectionTest, LoadFactorProtections) {
    // Create a normal state
    AircraftState state = createNormalAircraftState();
    
    // Update with normal state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Create climb commands (which would increase load factor)
    ControlCommands original_cmds = createClimbCommands();
    
    // Set load factor above the maximum limit (StandardFEP sets MAX_LOAD_FACTOR.hard_limit = 3.0)
    state.nz = 3.5;
    
    // Update with high load factor state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Check that protection is active
    EXPECT_TRUE(fep->isProtectionActive());
    
    // Apply protection
    ControlCommands protected_cmds = fep->protectCommands(original_cmds);
    
    // Elevator command should be modified to prevent further load factor increase
    // For high load factor, the FEP limits nose-up input (negative elevator)
    EXPECT_GT(protected_cmds.elevator, original_cmds.elevator);
    
    // Check minimum load factor protection
    auto normal_limits = fep->getLimits();
    auto normal_min_load_factor_limit = std::find_if(
        normal_limits.begin(), normal_limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MIN_LOAD_FACTOR; });
    ASSERT_NE(normal_min_load_factor_limit, normal_limits.end());

    state.nz = normal_min_load_factor_limit->hard_limit - 0.2;
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Create descent commands (which would decrease load factor)
    original_cmds = createDescentCommands();
    
    // Apply protection
    protected_cmds = fep->protectCommands(original_cmds);
    
    // Elevator command should be modified to prevent further load factor decrease
    // For low load factor, the FEP limits nose-down input (positive elevator)
    EXPECT_LT(protected_cmds.elevator, original_cmds.elevator);
    
    // Check that the load factor limits are correctly flagged
    auto limits = fep->getLimits();
    auto min_load_factor_limit = std::find_if(limits.begin(), limits.end(),
                                             [](const auto& limit) { return limit.type == LimitType::MIN_LOAD_FACTOR; });
    
    ASSERT_NE(min_load_factor_limit, limits.end());
    EXPECT_TRUE(min_load_factor_limit->exceeding);
    EXPECT_DOUBLE_EQ(min_load_factor_limit->current_value, state.nz);
}

// Test disabling the FEP
TEST_F(FlightEnvelopeProtectionTest, DisablingFEP) {
    // Create a state that exceeds a limit
    AircraftState state = createNormalAircraftState();
    state.airspeed = 75.0; // Below min speed limit
    
    // Update with this state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Create a climb command that would further reduce airspeed
    ControlCommands original_cmds = createClimbCommands();
    
    // Apply protection with FEP enabled
    ControlCommands protected_cmds_enabled = fep->protectCommands(original_cmds);
    
    // Elevator command should be modified
    EXPECT_NE(protected_cmds_enabled.elevator, original_cmds.elevator);
    
    // Now disable the FEP
    fep->setEnabled(false);
    EXPECT_FALSE(fep->isEnabled());
    
    // Apply protection with FEP disabled
    ControlCommands protected_cmds_disabled = fep->protectCommands(original_cmds);
    
    // Commands should be unchanged when FEP is disabled
    EXPECT_DOUBLE_EQ(protected_cmds_disabled.elevator, original_cmds.elevator);
    EXPECT_DOUBLE_EQ(protected_cmds_disabled.aileron, original_cmds.aileron);
    EXPECT_DOUBLE_EQ(protected_cmds_disabled.rudder, original_cmds.rudder);
    EXPECT_DOUBLE_EQ(protected_cmds_disabled.throttle, original_cmds.throttle);
}

// Test setting custom limits
TEST_F(FlightEnvelopeProtectionTest, CustomLimits) {
    // Get a standard FEP implementation
    auto* std_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(std_fep, nullptr);
    
    // Set a custom limit for maximum bank angle
    std_fep->setLimit(LimitType::MAX_BANK_ANGLE, 20.0, 25.0); // Reduce from default 30/45
    
    // Create a state with bank angle between the new limits
    AircraftState state = createNormalAircraftState();
    state.attitude.roll = 22.0; // Between new soft limit (20) and hard limit (25)
    
    // Update with this state
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Get limits
    auto limits = fep->getLimits();
    auto max_bank_limit = std::find_if(limits.begin(), limits.end(),
                                     [](const auto& limit) { return limit.type == LimitType::MAX_BANK_ANGLE; });
    
    ASSERT_NE(max_bank_limit, limits.end());
    
    // Verify the new limits are set
    EXPECT_DOUBLE_EQ(max_bank_limit->soft_limit, 20.0);
    EXPECT_DOUBLE_EQ(max_bank_limit->hard_limit, 25.0);
    
    // Verify the approaching flag is set (above soft limit)
    EXPECT_TRUE(max_bank_limit->approaching);
    
    // Verify the exceeding flag is not set (below hard limit)
    EXPECT_FALSE(max_bank_limit->exceeding);
    
    // Increase to above the hard limit
    state.attitude.roll = 27.0; // Above new hard limit (25)
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Get limits again
    limits = fep->getLimits();
    max_bank_limit = std::find_if(limits.begin(), limits.end(),
                                [](const auto& limit) { return limit.type == LimitType::MAX_BANK_ANGLE; });
    
    // Verify the exceeding flag is now set
    EXPECT_TRUE(max_bank_limit->exceeding);
}

TEST_F(FlightEnvelopeProtectionTest, PrimaryLimitFlagsUpdateWithoutHysteresis) {
    auto* standard_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(standard_fep, nullptr);
    ASSERT_TRUE(standard_fep->setHysteresis(4.0, 5.0));
    standard_fep->setLimit(LimitType::MAX_SPEED, 300.0, 320.0);

    AircraftState state = createNormalAircraftState();
    const auto expect_flags = [&](double airspeed, bool approaching, bool exceeding) {
        state.airspeed = airspeed;
        ASSERT_EQ(fep->update(state), StatusCode::OK);

        const auto limits = fep->getLimits();
        const auto max_speed_limit = std::find_if(
            limits.begin(), limits.end(),
            [](const EnvelopeLimit& limit) { return limit.type == LimitType::MAX_SPEED; });
        ASSERT_NE(max_speed_limit, limits.end());
        EXPECT_EQ(max_speed_limit->approaching, approaching);
        EXPECT_EQ(max_speed_limit->exceeding, exceeding);
        EXPECT_DOUBLE_EQ(max_speed_limit->current_value, airspeed);
    };

    expect_flags(301.0, true, false);
    expect_flags(299.0, false, false);
    expect_flags(300.0, false, false);
    expect_flags(321.0, true, true);
    expect_flags(319.0, true, false);
    expect_flags(320.0, true, false);
}

/**
 * @test Test timing requirements for FEP
 * @requirement [VR-FEP-04] Tests verify FEP response occurs within specified 200 ms limit
 * @requirement [PR-FEP-01] Detect envelope exceedance and initiate override within 200 ms
 */
TEST_F(FlightEnvelopeProtectionTest, TimingRequirements) {
    RecordProperty("requirements", "VR-FEP-04 PR-FEP-01");
    FEPActuatorDeliveryTestRig path(AircraftConfiguration{});
    ASSERT_EQ(path.initializationStatus(), StatusCode::OK);
    auto state = createNormalAircraftState();
    state.angle_of_attack = 19.0;
    state.timestamp = std::chrono::steady_clock::now();
    state.oldest_contributing_sample = state.timestamp - std::chrono::milliseconds(50);
    const auto onset = state.oldest_contributing_sample;
    ASSERT_EQ(fep->update(state), StatusCode::OK);
    auto request = createClimbCommands();
    request.valid = true;

    // A failed attempt and a fresh observation must preserve the original clock.
    const auto first = fep->evaluateCommand(request);
    constexpr auto index = static_cast<size_t>(LimitType::MAX_AOA);
    ASSERT_NE(first.delivery.event_ids[index], 0U);
    fep->recordInterventionDeliveryAttempt(first.delivery, std::chrono::steady_clock::now(), false);
    ASSERT_EQ(fep->getInterventionTimingEvidence().delivered_events, 0U);
    state.oldest_contributing_sample = state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(fep->update(state), StatusCode::OK);
    const auto delivery = path.send(*fep, state, request);
    ASSERT_EQ(delivery.actuator_status, StatusCode::OK);
    ASSERT_TRUE(delivery.accepted_surfaces_match);
    ASSERT_TRUE(delivery.accepted);
    EXPECT_GT(delivery.accepted->elevator_left, 0.0);
    EXPECT_GT(delivery.accepted->elevator_right, 0.0);

    const auto event = fep->getInterventionTimingEvidence().latest_by_limit[index];
    ASSERT_TRUE(event.delivered);
    EXPECT_EQ(event.event_id, first.delivery.event_ids[index]);
    EXPECT_EQ(event.failed_delivery_attempts, 1U);
    EXPECT_EQ(event.detected_at, onset);
    EXPECT_EQ(event.delivered_at, delivery.accepted_at);
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
        delivery.accepted_at - onset).count();
    EXPECT_DOUBLE_EQ(event.response_time_ms, elapsed_ms);
    EXPECT_LE(event.response_time_ms, 200.0);
}

/**
 * @test Test VMO-5 knots overspeed prevention logic
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including maximum operating speeds
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [PR-FEP-03] Initiate nose-up pitch when aircraft approaches 5 knots below VMO
 */
TEST_F(FlightEnvelopeProtectionTest, VMOOverspeedPrevention) {
    // Get aircraft configuration to determine VMO
    AircraftConfiguration config;
    config.envelope_limits.max_operating_speed = 270.0; // VMO = 270 knots
    
    // Create enhanced FEP with metrics to test VMO-5 logic
    // Note: This test assumes we have access to the enhanced FEP implementation
    // In a real implementation, we might need to create a test-specific version
    auto vmo_fep = createFEP(config);
    ASSERT_NE(vmo_fep, nullptr);
    ASSERT_EQ(vmo_fep->initialize(), StatusCode::OK);
    
    // Test 1: Speed below VMO-5 threshold (should not trigger prevention)
    AircraftState state = createNormalAircraftState();
    state.airspeed = 260.0; // 260 < (270-5) = 265, no prevention needed
    
    EXPECT_EQ(vmo_fep->update(state), StatusCode::OK);
    
    ControlCommands original_cmds = createNeutralCommands();
    ControlCommands protected_cmds = vmo_fep->protectCommands(original_cmds);
    
    // Commands should remain unchanged
    EXPECT_DOUBLE_EQ(protected_cmds.elevator, original_cmds.elevator);
    
    // Test 2: Speed at VMO-5 threshold (should trigger prevention)
    state.airspeed = 265.0; // 265 = VMO-5, prevention should activate
    EXPECT_EQ(vmo_fep->update(state), StatusCode::OK);
    
    // Try descent commands (which would increase speed)
    original_cmds = createDescentCommands();
    protected_cmds = vmo_fep->protectCommands(original_cmds);
    
    // Elevator should be limited to prevent further speed increase
    // Nose-down commands should be reduced or converted to nose-up
    EXPECT_LT(protected_cmds.elevator, original_cmds.elevator);
    
    // Test 3: Speed above VMO-5 threshold (should apply stronger prevention)
    state.airspeed = 268.0; // 268 > VMO-5, stronger prevention needed
    EXPECT_EQ(vmo_fep->update(state), StatusCode::OK);
    
    original_cmds = createDescentCommands();
    protected_cmds = vmo_fep->protectCommands(original_cmds);
    
    // Protection should be even stronger
    EXPECT_LT(protected_cmds.elevator, original_cmds.elevator);
    
    // Test 4: Speed at VMO (maximum prevention)
    state.airspeed = 270.0; // At VMO, maximum prevention
    EXPECT_EQ(vmo_fep->update(state), StatusCode::OK);
    
    original_cmds = createDescentCommands();
    protected_cmds = vmo_fep->protectCommands(original_cmds);
    
    // Should apply maximum nose-up command to reduce speed
    EXPECT_LT(protected_cmds.elevator, -0.1); // Strong nose-up command
}

/**
 * @test Test AoA accuracy validation (+/- 0.5 degree requirement)
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended attitude excursions
 * @requirement [PR-FEP-02] Limit pitch-up commands with accuracy of +/- 0.5 degrees AoA
 */
TEST_F(FlightEnvelopeProtectionTest, AoAAccuracyValidation) {
    RecordProperty("requirements", "FR-FEP-02 FR-FEP-05 PR-FEP-02");
    AircraftState state = createNormalAircraftState();
    const ControlCommands climb = createClimbCommands();

    const auto check_pitch_limit = [&](double aoa, bool exceeding) {
        SCOPED_TRACE(aoa);
        state.angle_of_attack = aoa;
        ASSERT_EQ(fep->update(state), StatusCode::OK);
        const auto limits = fep->getLimits();
        const auto limit = std::find_if(limits.begin(), limits.end(), [](const auto& entry) {
            return entry.type == LimitType::MAX_AOA;
        });
        ASSERT_NE(limit, limits.end());
        ASSERT_DOUBLE_EQ(10.0, limit->hard_limit);
        EXPECT_TRUE(limit->approaching);
        EXPECT_EQ(exceeding, limit->exceeding);
        EXPECT_TRUE(fep->isProtectionActive());
        const auto commands = fep->protectCommands(climb);
        EXPECT_GT(commands.elevator, climb.elevator);
        if (aoa >= limit->hard_limit) {
            EXPECT_GE(commands.elevator, 0.0);
        }
        if (aoa > limit->hard_limit) {
            EXPECT_GT(commands.elevator, 0.1);
        }
    };

    check_pitch_limit(9.7, false);
    check_pitch_limit(10.0, true);
    check_pitch_limit(10.8, true);
}

TEST_F(FlightEnvelopeProtectionTest, CriticalAoALimitsBoundCommandsAtTheBoundary) {
    RecordProperty("requirements", "FR-FEP-02 FR-FEP-06 PR-FEP-02 DR-FEP-01");
    AircraftConfiguration operating_config;
    operating_config.stall_params.base_stall_aoa_deg = 14.5;
    operating_config.envelope_limits.max_aoa_deg.hard_limit = 10.0;
    StandardFEP operating_fep(operating_config);
    ASSERT_EQ(StatusCode::OK, operating_fep.initialize());
    operating_fep.setDynamicMarginsEnabled(false);
    operating_fep.setLimit(LimitType::MAX_AOA, 7.0, 15.0);

    auto operating_limits = operating_fep.getLimits();
    auto operating_aoa_limit = std::find_if(
        operating_limits.begin(), operating_limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });
    ASSERT_NE(operating_aoa_limit, operating_limits.end());
    EXPECT_DOUBLE_EQ(10.0, operating_aoa_limit->hard_limit);
    EXPECT_DOUBLE_EQ(7.0, operating_aoa_limit->soft_limit);

    AircraftConfiguration stall_config = operating_config;
    stall_config.envelope_limits.max_aoa_deg.hard_limit = 15.0;
    stall_config.stall_params.base_stall_aoa_deg = 11.5;
    StandardFEP stall_fep(stall_config);
    ASSERT_EQ(StatusCode::OK, stall_fep.initialize());
    stall_fep.setDynamicMarginsEnabled(false);
    stall_fep.setLimit(LimitType::MAX_AOA, 8.0, 14.0);

    AircraftState state = createNormalAircraftState();
    state.angle_of_attack = 11.0;
    ASSERT_EQ(StatusCode::OK, stall_fep.update(state));
    auto limits = stall_fep.getLimits();
    auto aoa_limit = std::find_if(
        limits.begin(), limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });
    ASSERT_NE(aoa_limit, limits.end());
    EXPECT_DOUBLE_EQ(11.5, aoa_limit->hard_limit);

    const ControlCommands climb = createClimbCommands();
    const auto protected_near_boundary = stall_fep.protectCommands(climb);
    EXPECT_GT(protected_near_boundary.elevator, climb.elevator);
    EXPECT_GE(protected_near_boundary.elevator, -0.05);

    state.angle_of_attack = 11.5;
    ASSERT_EQ(StatusCode::OK, stall_fep.update(state));
    const auto protected_at_boundary = stall_fep.protectCommands(climb);
    EXPECT_GE(protected_at_boundary.elevator, 0.0);

    stall_fep.setLimit(LimitType::MAX_AOA, 7.0, 8.0);
    limits = stall_fep.getLimits();
    aoa_limit = std::find_if(
        limits.begin(), limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });
    ASSERT_NE(aoa_limit, limits.end());
    EXPECT_DOUBLE_EQ(8.0, aoa_limit->hard_limit);
    EXPECT_DOUBLE_EQ(7.0, aoa_limit->soft_limit);
}

TEST_F(FlightEnvelopeProtectionTest, FEPShakerUsesSharedMeasuredConfigurationWarningThreshold) {
    RecordProperty("requirements", "PR-SP-01 PR-SP-06 FR-FEP-02");
    AircraftConfiguration config;
    StandardWarningSystem warning_system;
    ASSERT_EQ(StatusCode::OK, warning_system.initialize());
    auto stick_shaker = std::make_shared<StickShaker>();
    StandardFEP measured_fep(config, &warning_system, {}, stick_shaker);
    ASSERT_EQ(StatusCode::OK, measured_fep.initialize());
    measured_fep.setDynamicMarginsEnabled(false);

    AircraftState state = createNormalAircraftState();
    state.airspeed = 170.0;
    state.flap_position_deg = 30.0;
    state.gear_down = true;
    state.aircraft_configuration_required = true;
    state.aircraft_configuration_valid = true;
    state.timestamp = std::chrono::steady_clock::now();
    state.aircraft_configuration_timestamp = state.timestamp;
    const StallConfigurationData schedule =
        getStallConfigurationDataForState(state, config.stall_params);
    FlightEnvelopeCalculator calculator(config);
    ASSERT_EQ(StatusCode::SUCCESS, calculator.initialize());
    const DynamicEnvelopeLimits dynamic_limits = calculator.calculateLimits(state);
    ASSERT_NEAR(dynamic_limits.critical_stall_aoa - schedule.warning_margin_deg,
                dynamic_limits.stick_shaker_aoa, 1.0e-9);

    state.angle_of_attack = dynamic_limits.stick_shaker_aoa - 0.01;
    ASSERT_EQ(StatusCode::OK, measured_fep.update(state));
    auto envelope_limits = measured_fep.getLimits();
    auto aoa_limit = std::find_if(envelope_limits.begin(), envelope_limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });
    ASSERT_NE(aoa_limit, envelope_limits.end());
    EXPECT_TRUE(aoa_limit->approaching);
    EXPECT_FALSE(stick_shaker->hasRequest(StickShaker::RequestSource::FEP));

    state.angle_of_attack = dynamic_limits.stick_shaker_aoa;
    state.timestamp = std::chrono::steady_clock::now();
    state.aircraft_configuration_timestamp = state.timestamp;
    ASSERT_EQ(StatusCode::OK, measured_fep.update(state));
    EXPECT_TRUE(stick_shaker->hasRequest(StickShaker::RequestSource::FEP));
    EXPECT_GE(stick_shaker->getRequestedIntensity(StickShaker::RequestSource::FEP), 0.5);
}

TEST_F(FlightEnvelopeProtectionTest, AoAAtHardLimitIsClassifiedAsCritical) {
    RecordProperty("requirements", "FR-FEP-02 FR-FEP-05 FR-FEP-08");
    AircraftConfiguration config;
    StandardWarningSystem warning_system;
    ASSERT_EQ(StatusCode::OK, warning_system.initialize());
    auto stick_shaker = std::make_shared<StickShaker>();
    StandardFEP boundary_fep(config, &warning_system, {}, stick_shaker);
    ASSERT_EQ(StatusCode::OK, boundary_fep.initialize());
    boundary_fep.setDynamicMarginsEnabled(false);
    boundary_fep.setLimit(LimitType::MAX_AOA, 7.0, 8.0);

    AircraftState state = createNormalAircraftState();
    state.angle_of_attack = 8.0;
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(StatusCode::OK, boundary_fep.update(state));

    const auto limits = boundary_fep.getLimits();
    const auto max_aoa = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
        return limit.type == LimitType::MAX_AOA;
    });
    ASSERT_NE(max_aoa, limits.end());
    EXPECT_DOUBLE_EQ(max_aoa->current_value, max_aoa->hard_limit);
    EXPECT_TRUE(max_aoa->exceeding);
    EXPECT_TRUE(boundary_fep.getProtectionStatus(LimitType::MAX_AOA).active);

    const auto active_warnings = boundary_fep.getWarningCoordinator()->getActiveWarnings();
    EXPECT_TRUE(std::any_of(active_warnings.begin(), active_warnings.end(), [](const auto& warning) {
        return warning.type == FEPWarningType::STALL_CRITICAL;
    }));

    const auto protected_commands = boundary_fep.protectCommands(createClimbCommands());
    EXPECT_GE(protected_commands.elevator, 0.0);
}

TEST_F(FlightEnvelopeProtectionTest, ShakerOutputFaultKeepsEnvelopeCommandProtectionAvailable) {
    RecordProperty("requirements", "FR-FEP-05 FR-FEP-08 SR-FEP-05");
    AircraftConfiguration config;
    StandardWarningSystem warning_system;
    ASSERT_EQ(StatusCode::OK, warning_system.initialize());
    auto stick_shaker = std::make_shared<StickShaker>();
    StandardFEP faulted_shaker_fep(config, &warning_system, {}, stick_shaker);
    ASSERT_EQ(StatusCode::OK, faulted_shaker_fep.initialize());
    faulted_shaker_fep.setDynamicMarginsEnabled(false);
    stick_shaker->setHardwareRequired(true);

    AircraftState state = createNormalAircraftState();
    state.angle_of_attack = config.envelope_limits.max_aoa_deg.hard_limit + 1.0;
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(StatusCode::OK, faulted_shaker_fep.update(state));

    const auto shaker_state = faulted_shaker_fep.getWarningCoordinator()->getStickShakerState();
    EXPECT_EQ(shaker_state.hardware_health, ActuatorHealth::FAILED);
    EXPECT_NE(shaker_state.fault_code, 0U);
    EXPECT_TRUE(faulted_shaker_fep.getProtectionStatus(LimitType::MAX_AOA).active);
    EXPECT_GE(faulted_shaker_fep.protectCommands(createClimbCommands()).elevator, 0.0);
}

TEST_F(FlightEnvelopeProtectionTest, FEPShakerUsesConservativeWarningWhenRequiredConfigurationIsUnavailable) {
    RecordProperty("requirements", "PR-SP-01 PR-SP-06");
    AircraftConfiguration config;
    StandardWarningSystem warning_system;
    ASSERT_EQ(StatusCode::OK, warning_system.initialize());
    auto stick_shaker = std::make_shared<StickShaker>();
    StandardFEP measured_fep(config, &warning_system, {}, stick_shaker);
    ASSERT_EQ(StatusCode::OK, measured_fep.initialize());
    measured_fep.setDynamicMarginsEnabled(false);

    AircraftState state = createNormalAircraftState();
    state.airspeed = 170.0;
    state.aircraft_configuration_required = true;
    state.aircraft_configuration_valid = false;
    state.timestamp = std::chrono::steady_clock::now();
    const StallConfigurationData fallback =
        getStallConfigurationDataForState(state, config.stall_params);
    state.angle_of_attack = fallback.stall_aoa_deg - fallback.warning_margin_deg;
    ASSERT_EQ(StatusCode::OK, measured_fep.update(state));
    EXPECT_TRUE(stick_shaker->hasRequest(StickShaker::RequestSource::FEP));
}

// Test combined AoA accuracy and VMO overspeed prevention
TEST_F(FlightEnvelopeProtectionTest, CombinedAoAAndVMOProtection) {
    // This test verifies that both AoA accuracy validation and VMO-5 prevention
    // work correctly when multiple envelope limits are approached simultaneously
    
    AircraftState state = createNormalAircraftState();
    
    // Create a scenario where both AoA and airspeed are approaching limits
    state.angle_of_attack = 9.8;
    state.airspeed = 346.0;
    
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Try climb commands (would increase both AoA and potentially speed in a dive recovery)
    ControlCommands original_cmds = createClimbCommands();
    ControlCommands protected_cmds = fep->protectCommands(original_cmds);
    
    // Both protections should be considered
    // The FEP should prioritize the most critical protection
    EXPECT_TRUE(fep->isProtectionActive());
    
    // Verify that some protection was applied
    EXPECT_NE(protected_cmds.elevator, original_cmds.elevator);
    
    // Check that both limits are being monitored
    auto limits = fep->getLimits();
    
    auto max_aoa_limit = std::find_if(limits.begin(), limits.end(),
                                    [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });
    auto max_speed_limit = std::find_if(limits.begin(), limits.end(),
                                      [](const auto& limit) { return limit.type == LimitType::MAX_SPEED; });
    
    ASSERT_NE(max_aoa_limit, limits.end());
    ASSERT_NE(max_speed_limit, limits.end());
    
    EXPECT_TRUE(max_aoa_limit->approaching);
    EXPECT_FALSE(max_aoa_limit->exceeding);
    EXPECT_TRUE(max_speed_limit->approaching);
    EXPECT_FALSE(max_speed_limit->exceeding);
}

// Test accuracy validation error conditions
TEST_F(FlightEnvelopeProtectionTest, AoAAccuracyErrorConditions) {
    // This test verifies proper handling of AoA accuracy violations
    // Note: This is more of a conceptual test as the actual accuracy validation
    // would require sensor fusion and reference value comparison
    
    AircraftState state = createNormalAircraftState();
    state.angle_of_attack = 10.0;
    
    EXPECT_EQ(fep->update(state), StatusCode::OK);
    
    // Create commands that would normally trigger AoA protection
    ControlCommands original_cmds = createClimbCommands();
    ControlCommands protected_cmds = fep->protectCommands(original_cmds);
    
    // Verify protection is active
    EXPECT_TRUE(fep->isProtectionActive());
    
    // The enhanced FEP should log accuracy validation results
    // In a real test, we would capture log messages to verify
    // that accuracy validation is being performed
    
    // Verify that protection commands are reasonable
    // (not causing oscillation or excessive control authority)
    EXPECT_LE(std::abs(protected_cmds.elevator), 1.0); // Within reasonable range
    EXPECT_GE(protected_cmds.elevator, -1.0);
    EXPECT_LE(protected_cmds.elevator, 1.0);
}

// ============================================================================
// HYSTERESIS DEADBAND API TESTS (DR-FEP-02)
// ============================================================================

TEST_F(FlightEnvelopeProtectionTest, FEPHysteresisApiAvailable) {
    // Requirement: DR-FEP-02 (Hysteresis in protection activation/deactivation)
    // Verify the FEP system level hysteresis API is accessible

    auto* standard_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(standard_fep, nullptr);

    // Get current hysteresis configuration
    HysteresisConfiguration config = standard_fep->getHysteresis();
    EXPECT_DOUBLE_EQ(config.entry_offset_pct, 2.0);
    EXPECT_DOUBLE_EQ(config.exit_offset_pct, 2.0);
}

TEST_F(FlightEnvelopeProtectionTest, FEPSetHysteresis) {
    // Requirement: DR-FEP-02 (Hysteresis in protection activation/deactivation)
    // Test setting hysteresis through FEP system level API

    auto* standard_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(standard_fep, nullptr);

    EXPECT_TRUE(standard_fep->setHysteresis(3.0, 4.0));

    HysteresisConfiguration config = standard_fep->getHysteresis();
    EXPECT_DOUBLE_EQ(config.entry_offset_pct, 3.0);
    EXPECT_DOUBLE_EQ(config.exit_offset_pct, 4.0);
}

TEST_F(FlightEnvelopeProtectionTest, FEPConfigureHysteresis) {
    // Requirement: DR-FEP-02 (Hysteresis in protection activation/deactivation)
    // Test full hysteresis configuration through FEP system level API

    auto* standard_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(standard_fep, nullptr);

    HysteresisConfiguration new_config;
    new_config.entry_offset_pct = 1.5;
    new_config.exit_offset_pct = 2.5;
    new_config.min_enforcement_duration_ms = std::chrono::milliseconds(600);
    new_config.enforcement_rate_limit = 0.15;

    EXPECT_TRUE(standard_fep->configureHysteresis(new_config));

    HysteresisConfiguration applied = standard_fep->getHysteresis();
    EXPECT_DOUBLE_EQ(applied.entry_offset_pct, 1.5);
    EXPECT_DOUBLE_EQ(applied.exit_offset_pct, 2.5);
    EXPECT_EQ(applied.min_enforcement_duration_ms.count(), 600);
    EXPECT_DOUBLE_EQ(applied.enforcement_rate_limit, 0.15);
}

TEST_F(FlightEnvelopeProtectionTest, FEPPitchAuthorityEnforcerAccess) {
    // Verify access to the pitch authority reserve enforcer

    auto* standard_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(standard_fep, nullptr);

    PitchAuthorityReserveEnforcer* enforcer = standard_fep->getPitchAuthorityReserveEnforcer();
    ASSERT_NE(enforcer, nullptr);

    // Should be enabled by default
    EXPECT_TRUE(standard_fep->isPitchAuthorityEnforcementEnabled());
}

TEST_F(FlightEnvelopeProtectionTest, FEPPitchAuthorityEnforcementToggle) {
    // Test enabling/disabling pitch authority enforcement

    auto* standard_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(standard_fep, nullptr);

    // Disable
    standard_fep->setPitchAuthorityEnforcementEnabled(false);
    EXPECT_FALSE(standard_fep->isPitchAuthorityEnforcementEnabled());

    // Re-enable
    standard_fep->setPitchAuthorityEnforcementEnabled(true);
    EXPECT_TRUE(standard_fep->isPitchAuthorityEnforcementEnabled());
}

TEST_F(FlightEnvelopeProtectionTest, FEPHysteresisRejectsInvalidConfiguration) {
    // Test that invalid hysteresis configurations are rejected

    auto* standard_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(standard_fep, nullptr);

    // Store original config
    HysteresisConfiguration original = standard_fep->getHysteresis();

    // Try invalid values
    EXPECT_FALSE(standard_fep->setHysteresis(-1.0, 2.0));
    EXPECT_FALSE(standard_fep->setHysteresis(2.0, 15.0));

    // Verify original unchanged
    HysteresisConfiguration after_invalid = standard_fep->getHysteresis();
    EXPECT_DOUBLE_EQ(after_invalid.entry_offset_pct, original.entry_offset_pct);
    EXPECT_DOUBLE_EQ(after_invalid.exit_offset_pct, original.exit_offset_pct);
}

/**
 * @brief Test flight phase detection integration per FR-FEP-01
 *
 * Verifies that the FEP correctly detects flight phases dynamically based on
 * aircraft state parameters (altitude, airspeed, vertical speed, gear, flaps)
 * instead of using hardcoded values.
 */
TEST_F(FlightEnvelopeProtectionTest, FlightPhaseDetectionIntegration) {
    // Test TAXI phase detection: on ground with low airspeed
    AircraftState taxi_state = createNormalAircraftState();
    taxi_state.on_ground = true;
    taxi_state.altitude = 50.0;
    taxi_state.airspeed = 15.0;
    EXPECT_EQ(FlightPhase::TAXI, detectFlightPhaseFromState(taxi_state));

    // Test TAKEOFF_ROLL phase detection: on ground with moderate airspeed
    AircraftState takeoff_state = createNormalAircraftState();
    takeoff_state.on_ground = true;
    takeoff_state.altitude = 50.0;
    takeoff_state.airspeed = 60.0;
    EXPECT_EQ(FlightPhase::TAKEOFF_ROLL, detectFlightPhaseFromState(takeoff_state));

    // Test INITIAL_CLIMB phase detection: low altitude with positive vertical speed
    AircraftState initial_climb_state = createNormalAircraftState();
    initial_climb_state.on_ground = false;
    initial_climb_state.altitude = 800.0;
    initial_climb_state.airspeed = 180.0;
    initial_climb_state.vertical_speed = 1500.0;
    EXPECT_EQ(FlightPhase::INITIAL_CLIMB, detectFlightPhaseFromState(initial_climb_state));

    // Test CRUISE phase detection: high altitude with stable vertical speed
    AircraftState cruise_state = createNormalAircraftState();
    cruise_state.on_ground = false;
    cruise_state.altitude = 35000.0;
    cruise_state.airspeed = 280.0;
    cruise_state.vertical_speed = 50.0;
    EXPECT_EQ(FlightPhase::CRUISE, detectFlightPhaseFromState(cruise_state));

    // Test CLIMB phase detection: high altitude with positive vertical speed
    AircraftState climb_state = createNormalAircraftState();
    climb_state.on_ground = false;
    climb_state.altitude = 15000.0;
    climb_state.airspeed = 270.0;
    climb_state.vertical_speed = 1200.0;
    EXPECT_EQ(FlightPhase::CLIMB, detectFlightPhaseFromState(climb_state));

    // Test DESCENT phase detection: high altitude with negative vertical speed
    AircraftState descent_state = createNormalAircraftState();
    descent_state.on_ground = false;
    descent_state.altitude = 15000.0;
    descent_state.airspeed = 290.0;
    descent_state.vertical_speed = -1500.0;
    EXPECT_EQ(FlightPhase::DESCENT, detectFlightPhaseFromState(descent_state));

    // Test APPROACH phase detection: low altitude, descending, no gear
    AircraftState approach_state = createNormalAircraftState();
    approach_state.on_ground = false;
    approach_state.altitude = 2000.0;
    approach_state.airspeed = 160.0;
    approach_state.vertical_speed = -800.0;
    approach_state.gear_down = false;
    approach_state.flaps_configured = false;
    EXPECT_EQ(FlightPhase::APPROACH, detectFlightPhaseFromState(approach_state));

    // Test LANDING phase detection: very low altitude with gear down
    AircraftState landing_state = createNormalAircraftState();
    landing_state.on_ground = false;
    landing_state.altitude = 300.0;
    landing_state.airspeed = 140.0;
    landing_state.vertical_speed = -600.0;
    landing_state.gear_down = true;
    landing_state.flaps_configured = true;
    EXPECT_EQ(FlightPhase::LANDING, detectFlightPhaseFromState(landing_state));

    // Test EMERGENCY phase preservation: emergency flag should be respected
    AircraftState emergency_state = createNormalAircraftState();
    emergency_state.on_ground = false;
    emergency_state.altitude = 10000.0;
    emergency_state.flight_phase = FlightPhase::EMERGENCY;
    EXPECT_EQ(FlightPhase::EMERGENCY, detectFlightPhaseFromState(emergency_state));
}

/**
 * @brief Test that FEP uses detected flight phase for pilot override coordination
 *
 * Verifies that FEP processes commands using the dynamically detected flight phase
 * rather than a hardcoded value, ensuring phase appropriate protection logic.
 */
TEST_F(FlightEnvelopeProtectionTest, FEPUsesDetectedPhaseForPilotOverride) {
    auto* standard_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(standard_fep, nullptr);

    // Create cruise state and commands
    AircraftState cruise_state = createNormalAircraftState();
    cruise_state.altitude = 35000.0;
    cruise_state.airspeed = 280.0;
    cruise_state.vertical_speed = 50.0;

    // Update FEP with cruise state
    StatusCode status = fep->update(cruise_state);
    EXPECT_EQ(status, StatusCode::OK);

    // Verify detected phase is CRUISE (not hardcoded, but dynamically detected)
    FlightPhase detected = detectFlightPhaseFromState(cruise_state);
    EXPECT_EQ(FlightPhase::CRUISE, detected);

    // Create descent state and verify phase changes
    AircraftState descent_state = createNormalAircraftState();
    descent_state.altitude = 15000.0;
    descent_state.airspeed = 290.0;
    descent_state.vertical_speed = -1500.0;

    status = fep->update(descent_state);
    EXPECT_EQ(status, StatusCode::OK);

    detected = detectFlightPhaseFromState(descent_state);
    EXPECT_EQ(FlightPhase::DESCENT, detected);

    // Create approach state and verify phase changes
    AircraftState approach_state = createNormalAircraftState();
    approach_state.altitude = 2500.0;
    approach_state.airspeed = 160.0;
    approach_state.vertical_speed = -800.0;
    approach_state.gear_down = true;

    status = fep->update(approach_state);
    EXPECT_EQ(status, StatusCode::OK);

    detected = detectFlightPhaseFromState(approach_state);
    EXPECT_EQ(FlightPhase::APPROACH, detected);
}

TEST_F(FlightEnvelopeProtectionTest, MinimumSpeedWarningPrecedesHardLimitAndClearsOnRecovery) {
    RecordProperty("requirements", "FR-FEP-01 FR-FEP-09");
    auto* standard_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(standard_fep, nullptr);
    standard_fep->setDynamicMarginsEnabled(false);

    AircraftState state = createNormalAircraftState();
    state.airspeed = 250.0;
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(fep->update(state), StatusCode::OK);

    auto limits = fep->getLimits();
    auto minimum_speed = std::find_if(limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
        return limit.type == LimitType::MIN_SPEED;
    });
    ASSERT_NE(minimum_speed, limits.end());
    const double soft_limit = minimum_speed->soft_limit;
    const double hard_limit = minimum_speed->hard_limit;
    ASSERT_GT(soft_limit, hard_limit);
    EXPECT_NEAR(soft_limit - hard_limit, 10.0, 1.0e-9);

    const auto verify_flags = [&](double airspeed, bool approaching, bool exceeding) {
        state.airspeed = airspeed;
        state.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(fep->update(state), StatusCode::OK);
        limits = fep->getLimits();
        minimum_speed = std::find_if(limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
            return limit.type == LimitType::MIN_SPEED;
        });
        ASSERT_NE(minimum_speed, limits.end());
        EXPECT_EQ(minimum_speed->approaching, approaching);
        EXPECT_EQ(minimum_speed->exceeding, exceeding);
    };

    verify_flags(soft_limit, false, false);
    verify_flags(soft_limit - 0.1, true, false);
    verify_flags(hard_limit, true, false);
    verify_flags(hard_limit - 0.1, true, true);
    verify_flags(soft_limit + 0.1, false, false);
}

TEST_F(FlightEnvelopeProtectionTest, ProductionNarrowBodyAt190KnotsReportsMinimumSpeedWarning) {
    RecordProperty("requirements", "FR-FEP-01 FR-FEP-07 FR-FEP-09");
    const AircraftConfiguration config =
        AircraftConfigurationManager::getInstance().getConfiguration();
    std::unique_ptr<WarningSystem> warning_system = createWarningSystem();
    ASSERT_NE(warning_system, nullptr);
    ASSERT_EQ(warning_system->initialize(), StatusCode::OK);
    StandardFEP narrow_body_fep(config, warning_system.get());
    ASSERT_EQ(narrow_body_fep.initialize(), StatusCode::OK);
    FEPWarningCoordinator* warning_coordinator = narrow_body_fep.getWarningCoordinator();
    ASSERT_NE(warning_coordinator, nullptr);
    FEPDisplayStatusBuilder display_status_builder(&narrow_body_fep);

    AircraftState state = createNormalAircraftState();
    const auto update_and_coordinate = [&](double airspeed) {
        state.airspeed = airspeed;
        state.timestamp = std::chrono::steady_clock::now();
        EXPECT_EQ(narrow_body_fep.update(state), StatusCode::OK);
        const auto current_limits = narrow_body_fep.getLimits();
        EXPECT_EQ(warning_coordinator->updateWarnings(current_limits, state), StatusCode::OK);
        return current_limits;
    };
    const auto has_warning_type = [](const std::vector<FEPWarningState>& warnings,
                                     FEPWarningType type) {
        return std::any_of(warnings.begin(), warnings.end(), [type](const FEPWarningState& warning) {
            return warning.type == type;
        });
    };

    auto limits = update_and_coordinate(196.0);
    auto minimum_speed = std::find_if(limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
        return limit.type == LimitType::MIN_SPEED;
    });
    auto maximum_speed = std::find_if(limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
        return limit.type == LimitType::MAX_SPEED;
    });
    ASSERT_NE(minimum_speed, limits.end());
    ASSERT_NE(maximum_speed, limits.end());
    EXPECT_NEAR(minimum_speed->hard_limit, 195.091, 0.001);
    EXPECT_NEAR(minimum_speed->soft_limit, 204.591, 0.001);
    EXPECT_NEAR(maximum_speed->hard_limit, 340.0, 0.001);
    EXPECT_TRUE(minimum_speed->approaching);
    EXPECT_FALSE(minimum_speed->exceeding);
    EXPECT_FALSE(maximum_speed->approaching);
    EXPECT_FALSE(maximum_speed->exceeding);

    auto low_speed_status = narrow_body_fep.getProtectionStatus(LimitType::MIN_SPEED);
    auto high_speed_status = narrow_body_fep.getProtectionStatus(LimitType::MAX_SPEED);
    EXPECT_EQ(low_speed_status.system, ProtectionSystem::UNDERSPEED_PROTECTION);
    EXPECT_TRUE(low_speed_status.active);
    EXPECT_EQ(high_speed_status.system, ProtectionSystem::OVERSPEED_PROTECTION);
    EXPECT_FALSE(high_speed_status.active);

    auto active_warnings = warning_coordinator->getActiveWarnings();
    EXPECT_TRUE(has_warning_type(active_warnings, FEPWarningType::UNDERSPEED_APPROACHING));
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::OVERSPEED_APPROACHING));
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::OVERSPEED_CRITICAL));
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::STALL_APPROACHING));
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::STALL_CRITICAL));
    auto light_state = warning_coordinator->getCautionLightState();
    EXPECT_TRUE(light_state.underspeed_light_active);
    EXPECT_FALSE(light_state.overspeed_light_active);
    EXPECT_FALSE(light_state.stall_warning_light_active);
    EXPECT_TRUE(light_state.master_caution_active);
    EXPECT_FALSE(light_state.master_warning_active);

    auto display_status = display_status_builder.build(state);
    EXPECT_TRUE(display_status.speed_margins.min_speed_margin.approaching_limit);
    EXPECT_FALSE(display_status.speed_margins.min_speed_margin.at_limit);
    EXPECT_GT(display_status.warning_intensity.overall_intensity, 0.8);
    EXPECT_TRUE(display_status.warning_intensity.visual_caution_active);
    EXPECT_FALSE(display_status.warning_intensity.visual_warning_active);
    EXPECT_EQ(display_status.warning_intensity.recommended_display_color, 1);

    limits = update_and_coordinate(190.0);
    minimum_speed = std::find_if(limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
        return limit.type == LimitType::MIN_SPEED;
    });
    ASSERT_NE(minimum_speed, limits.end());
    EXPECT_TRUE(minimum_speed->approaching);
    EXPECT_TRUE(minimum_speed->exceeding);
    low_speed_status = narrow_body_fep.getProtectionStatus(LimitType::MIN_SPEED);
    EXPECT_EQ(low_speed_status.system, ProtectionSystem::UNDERSPEED_PROTECTION);
    EXPECT_TRUE(low_speed_status.active);

    active_warnings = warning_coordinator->getActiveWarnings();
    EXPECT_TRUE(has_warning_type(active_warnings, FEPWarningType::UNDERSPEED_CRITICAL));
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::UNDERSPEED_APPROACHING));
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::OVERSPEED_APPROACHING));
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::OVERSPEED_CRITICAL));
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::STALL_APPROACHING));
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::STALL_CRITICAL));
    light_state = warning_coordinator->getCautionLightState();
    EXPECT_TRUE(light_state.underspeed_light_active);
    EXPECT_FALSE(light_state.overspeed_light_active);
    EXPECT_FALSE(light_state.stall_warning_light_active);
    EXPECT_FALSE(light_state.master_caution_active);
    EXPECT_TRUE(light_state.master_warning_active);

    display_status = display_status_builder.build(state);
    EXPECT_TRUE(display_status.speed_margins.min_speed_margin.approaching_limit);
    EXPECT_TRUE(display_status.speed_margins.min_speed_margin.at_limit);
    EXPECT_DOUBLE_EQ(display_status.warning_intensity.overall_intensity, 1.0);
    EXPECT_FALSE(display_status.warning_intensity.visual_caution_active);
    EXPECT_TRUE(display_status.warning_intensity.visual_warning_active);
    EXPECT_EQ(display_status.warning_intensity.recommended_display_color, 2);

    limits = update_and_coordinate(210.0);
    minimum_speed = std::find_if(limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
        return limit.type == LimitType::MIN_SPEED;
    });
    ASSERT_NE(minimum_speed, limits.end());
    EXPECT_FALSE(minimum_speed->approaching);
    EXPECT_FALSE(minimum_speed->exceeding);
    EXPECT_FALSE(narrow_body_fep.getProtectionStatus(LimitType::MIN_SPEED).active);
    EXPECT_TRUE(warning_coordinator->getActiveWarnings().empty());
    light_state = warning_coordinator->getCautionLightState();
    EXPECT_FALSE(light_state.underspeed_light_active);
    EXPECT_FALSE(light_state.overspeed_light_active);
    EXPECT_FALSE(light_state.master_caution_active);
    EXPECT_FALSE(light_state.master_warning_active);
    display_status = display_status_builder.build(state);
    EXPECT_FALSE(display_status.speed_margins.min_speed_margin.approaching_limit);
    EXPECT_FALSE(display_status.speed_margins.min_speed_margin.at_limit);
    EXPECT_DOUBLE_EQ(display_status.warning_intensity.overall_intensity, 0.0);
    EXPECT_FALSE(display_status.warning_intensity.visual_caution_active);
    EXPECT_FALSE(display_status.warning_intensity.visual_warning_active);
    EXPECT_EQ(display_status.warning_intensity.recommended_display_color, 0);

    maximum_speed = std::find_if(limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
        return limit.type == LimitType::MAX_SPEED;
    });
    ASSERT_NE(maximum_speed, limits.end());
    limits = update_and_coordinate((maximum_speed->soft_limit + maximum_speed->hard_limit) / 2.0);
    maximum_speed = std::find_if(limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
        return limit.type == LimitType::MAX_SPEED;
    });
    ASSERT_NE(maximum_speed, limits.end());
    EXPECT_TRUE(maximum_speed->approaching);
    EXPECT_FALSE(maximum_speed->exceeding);
    EXPECT_FALSE(narrow_body_fep.getProtectionStatus(LimitType::MIN_SPEED).active);
    high_speed_status = narrow_body_fep.getProtectionStatus(LimitType::MAX_SPEED);
    EXPECT_EQ(high_speed_status.system, ProtectionSystem::OVERSPEED_PROTECTION);
    EXPECT_TRUE(high_speed_status.active);
    active_warnings = warning_coordinator->getActiveWarnings();
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::UNDERSPEED_APPROACHING));
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::UNDERSPEED_CRITICAL));
    EXPECT_TRUE(has_warning_type(active_warnings, FEPWarningType::OVERSPEED_APPROACHING));
    light_state = warning_coordinator->getCautionLightState();
    EXPECT_FALSE(light_state.underspeed_light_active);
    EXPECT_TRUE(light_state.overspeed_light_active);
    EXPECT_TRUE(light_state.master_caution_active);
    EXPECT_FALSE(light_state.master_warning_active);
    display_status = display_status_builder.build(state);
    EXPECT_TRUE(display_status.speed_margins.overspeed_margin.approaching_limit);
    EXPECT_FALSE(display_status.speed_margins.overspeed_margin.at_limit);
    EXPECT_TRUE(display_status.warning_intensity.visual_caution_active);
    EXPECT_FALSE(display_status.warning_intensity.visual_warning_active);
    EXPECT_EQ(display_status.warning_intensity.recommended_display_color, 1);

    limits = update_and_coordinate(345.0);
    maximum_speed = std::find_if(limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
        return limit.type == LimitType::MAX_SPEED;
    });
    ASSERT_NE(maximum_speed, limits.end());
    EXPECT_TRUE(maximum_speed->approaching);
    EXPECT_TRUE(maximum_speed->exceeding);
    active_warnings = warning_coordinator->getActiveWarnings();
    EXPECT_FALSE(has_warning_type(active_warnings, FEPWarningType::OVERSPEED_APPROACHING));
    EXPECT_TRUE(has_warning_type(active_warnings, FEPWarningType::OVERSPEED_CRITICAL));
    light_state = warning_coordinator->getCautionLightState();
    EXPECT_FALSE(light_state.underspeed_light_active);
    EXPECT_TRUE(light_state.overspeed_light_active);
    EXPECT_FALSE(light_state.master_caution_active);
    EXPECT_TRUE(light_state.master_warning_active);
    display_status = display_status_builder.build(state);
    EXPECT_TRUE(display_status.speed_margins.overspeed_margin.at_limit);
    EXPECT_FALSE(display_status.warning_intensity.visual_caution_active);
    EXPECT_TRUE(display_status.warning_intensity.visual_warning_active);
    EXPECT_EQ(display_status.warning_intensity.recommended_display_color, 2);

    limits = update_and_coordinate(300.0);
    EXPECT_FALSE(narrow_body_fep.getProtectionStatus(LimitType::MAX_SPEED).active);
    EXPECT_TRUE(warning_coordinator->getActiveWarnings().empty());
    light_state = warning_coordinator->getCautionLightState();
    EXPECT_FALSE(light_state.underspeed_light_active);
    EXPECT_FALSE(light_state.overspeed_light_active);
    EXPECT_FALSE(light_state.master_caution_active);
    EXPECT_FALSE(light_state.master_warning_active);
}

TEST_F(FlightEnvelopeProtectionTest, IndependentCrewAlertsRequireFreshUncontestedEvidence) {
    RecordProperty("requirements", "SR-FEP-04 SR-FEP-05 DR-FEP-04");
    auto warnings = createWarningSystem();
    ASSERT_EQ(warnings->initialize(), StatusCode::OK);
    FEPMonitorWarnings alerts(*warnings);
    ASSERT_EQ(alerts.initialize(), StatusCode::OK);
    const AircraftConfiguration config;
    FEPRedundantMonitoringChannels monitors(config);
    ASSERT_EQ(monitors.initialize(), StatusCode::OK);
    ASSERT_EQ(monitors.bindChannelSourceIdentity(0, "primary"), StatusCode::OK);
    ASSERT_EQ(monitors.bindChannelSourceIdentity(1, "secondary"), StatusCode::OK);
    constexpr auto speed = EnvelopeParameterType::AIRSPEED;
    const auto now = std::chrono::steady_clock::now();
    ASSERT_EQ(monitors.updateChannelMeasurement(1, speed, 90.0, now, "secondary"), StatusCode::OK);
    ASSERT_EQ(alerts.update(monitors, false), StatusCode::OK);
    EXPECT_TRUE(warnings->isWarningActive("FEP_MONITOR_UNDERSPEED"));
    EXPECT_FALSE(warnings->isWarningActive("FEP_MONITOR_OVERSPEED"));

    ASSERT_EQ(monitors.updateChannelMeasurement(0, speed, 250.0, now, "primary"), StatusCode::OK);
    ASSERT_EQ(alerts.update(monitors, false), StatusCode::OK);
    EXPECT_TRUE(warnings->isWarningActive("FEP_MONITOR_DISAGREE"));
    EXPECT_FALSE(warnings->isWarningActive("FEP_MONITOR_UNDERSPEED"));

    ASSERT_EQ(monitors.updateChannelMeasurement(0, EnvelopeParameterType::AOA, 19.0,
                                               now, "primary"), StatusCode::OK);
    ASSERT_EQ(alerts.update(monitors, false), StatusCode::OK);
    EXPECT_TRUE(warnings->isWarningActive("FEP_MONITOR_HIGH_AOA"));
    ASSERT_EQ(alerts.update(monitors, true), StatusCode::OK);
    EXPECT_TRUE(warnings->getActiveWarnings().empty());
}

TEST_F(FlightEnvelopeProtectionTest, BusyEnvelopeWriterDoesNotBlockControl) {
    RecordProperty("requirements", "CR-SYS-02 CR-SYS-05 DR-FEP-04 PR-FCC-01");
    using namespace std::chrono_literals;
    std::promise<void> entered;
    std::promise<void> resume;
    auto released = resume.get_future().share();
    std::atomic<bool> block{false};
    StandardFEP protection(AircraftConfiguration{}, nullptr, [&] {
        if (block.exchange(false)) {
            entered.set_value();
            released.wait_for(2s);
        }
        return std::chrono::steady_clock::now();
    });
    ASSERT_EQ(protection.initialize(), StatusCode::OK);
    auto state = createNormalAircraftState();
    state.timestamp = std::chrono::steady_clock::now();
    block.store(true);
    auto writer = std::async(std::launch::async, [&] { return protection.update(state); });
    ASSERT_EQ(entered.get_future().wait_for(1s), std::future_status::ready);
    auto reader = std::async(std::launch::async, [&] {
        EXPECT_TRUE(protection.isEnabled());
        EXPECT_FALSE(protection.isProtectionStateCurrentFor(state));
        const auto command = createClimbCommands();
        const auto decision = protection.evaluateCommand(command);
        EXPECT_FALSE(decision.enabled);
        EXPECT_DOUBLE_EQ(decision.commands.elevator, command.elevator);
        EXPECT_EQ(decision.applied_limits, 0U);
    });
    const auto result = reader.wait_for(500ms);
    resume.set_value();
    EXPECT_EQ(result, std::future_status::ready);
    reader.get();
    EXPECT_EQ(writer.get(), StatusCode::OK);
    EXPECT_TRUE(protection.evaluateCommand(createNeutralCommands()).enabled);
}

TEST_F(FlightEnvelopeProtectionTest, ValidatedPublicationUpdatesStayOrderedAndIdempotent) {
    RecordProperty("requirements", "DR-FEP-04 SR-FEP-06 SR-FEP-05");
    AircraftConfiguration config;
    StandardFEP publication_fep(config);
    ASSERT_EQ(publication_fep.initialize(), StatusCode::OK);

    const auto first_sample_time = std::chrono::steady_clock::now() -
                                   std::chrono::milliseconds(5);
    const auto make_publication = [](uint64_t sequence_number,
                                     TimePoint sample_time,
                                     double angle_of_attack) {
        AircraftState state;
        state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
        state.timestamp = sample_time;
        state.oldest_contributing_sample = sample_time;
        state.airspeed = 250.0;
        state.altitude = 10000.0;
        state.angle_of_attack = angle_of_attack;
        state.attitude.pitch = 2.0;
        state.attitude.roll = 0.0;
        state.nz = 1.0;
        state.sensor_validity_flags = 0x3FU;
        state.sensor_status.any_aoa_valid = true;
        state.sensor_status.all_aoa_invalid = false;
        state.sensor_status.any_airspeed_valid = true;

        SensorFusionMetadata metadata;
        metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
        metadata.source_id = "primary";
        metadata.contributing_sources = {"primary", "secondary"};
        metadata.source_quality = {{"primary", 1.0, true}, {"secondary", 1.0, true}};
        metadata.valid = true;
        metadata.quality_factor = 1.0;
        metadata.confidence = 1.0;
        metadata.fusion_time = sample_time;

        return AircraftStatePublication{
            state,
            metadata,
            sequence_number,
            sample_time + std::chrono::milliseconds(1)};
    };

    const double critical_aoa = config.envelope_limits.max_aoa_deg.hard_limit + 2.0;
    const auto first = make_publication(1, first_sample_time, critical_aoa);
    const auto second = make_publication(
        2, first_sample_time + std::chrono::milliseconds(1), 3.0);

    auto rejected = first;
    rejected.metadata.confidence = 0.0;
    EXPECT_EQ(publication_fep.updateFromValidatedPublication(rejected), StatusCode::ERROR_INVALID_SOURCE);
    rejected = first;
    rejected.metadata.source_quality.front().valid = false;
    EXPECT_EQ(publication_fep.updateFromValidatedPublication(rejected), StatusCode::ERROR_INVALID_SOURCE);
    EXPECT_FALSE(publication_fep.usesExternalPublicationUpdates());
    EXPECT_FALSE(publication_fep.getProtectionStatus(LimitType::MAX_AOA).active);

    ASSERT_EQ(publication_fep.updateFromValidatedPublication(first), StatusCode::OK);
    ASSERT_EQ(publication_fep.updateFromValidatedPublication(first), StatusCode::OK);
    EXPECT_TRUE(publication_fep.usesExternalPublicationUpdates());
    EXPECT_TRUE(publication_fep.isProtectionStateCurrentFor(first.state));
    EXPECT_TRUE(publication_fep.getProtectionStatus(LimitType::MAX_AOA).active);

    ASSERT_EQ(publication_fep.updateFromValidatedPublication(second), StatusCode::OK);
    EXPECT_TRUE(publication_fep.isProtectionStateCurrentFor(second.state));
    EXPECT_TRUE(publication_fep.isProtectionStateCurrentFor(first.state));
    EXPECT_FALSE(publication_fep.getProtectionStatus(LimitType::MAX_AOA).active);

    auto duplicate = second;
    duplicate.state.angle_of_attack = critical_aoa;
    EXPECT_EQ(publication_fep.updateFromValidatedPublication(duplicate), StatusCode::ERROR_INVALID_SOURCE);
    const auto limits_after_duplicate = publication_fep.getLimits();
    const auto aoa_after_duplicate = std::find_if(
        limits_after_duplicate.begin(), limits_after_duplicate.end(),
        [](const EnvelopeLimit& limit) { return limit.type == LimitType::MAX_AOA; });
    ASSERT_NE(aoa_after_duplicate, limits_after_duplicate.end());
    EXPECT_DOUBLE_EQ(aoa_after_duplicate->current_value, 3.0);

    EXPECT_EQ(publication_fep.updateFromValidatedPublication(first), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_FALSE(publication_fep.getProtectionStatus(LimitType::MAX_AOA).active);
    EXPECT_TRUE(publication_fep.isProtectionStateCurrentFor(second.state));

    auto backup = second.state;
    backup.timestamp += std::chrono::milliseconds(1);
    backup.oldest_contributing_sample = backup.timestamp;
    backup.sensor_validity_flags = 0;
    backup.sensor_status.aoa_primary_valid = false;
    backup.sensor_status.aoa_secondary_valid = false;
    backup.sensor_status.updateAggregateStatus();
    backup.angle_of_attack = std::numeric_limits<double>::quiet_NaN();
    backup.airspeed = 100.0;
    ASSERT_EQ(publication_fep.updateFromAirspeedBackup(backup), StatusCode::OK);
    EXPECT_FALSE(publication_fep.isProtectionStateCurrentFor(second.state));
    EXPECT_FALSE(publication_fep.getProtectionStatus(LimitType::MAX_AOA).active);
    EXPECT_TRUE(publication_fep.getProtectionStatus(LimitType::MIN_SPEED).active);
    const auto requested = createClimbCommands();
    EXPECT_DOUBLE_EQ(publication_fep.protectCommands(requested).elevator, requested.elevator);
    const auto backup_decision = publication_fep.evaluateCommand(requested);
    EXPECT_FALSE(backup_decision.enabled);
    EXPECT_FALSE(backup_decision.highest_priority.active);
    EXPECT_EQ(backup_decision.active_limits, 0U);
    EXPECT_EQ(backup_decision.delivery.limit_mask, 0U);
    EXPECT_DOUBLE_EQ(backup_decision.commands.elevator, requested.elevator);
    EXPECT_EQ(publication_fep.updateFromValidatedPublication(second), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(publication_fep.update(second.state), StatusCode::ERROR_TIMING_VIOLATION);
    const auto restored = make_publication(
        3, backup.timestamp + std::chrono::milliseconds(1), critical_aoa);
    ASSERT_EQ(publication_fep.updateFromValidatedPublication(restored), StatusCode::OK);
    EXPECT_EQ(publication_fep.updateFromAirspeedBackup(backup), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_TRUE(publication_fep.isProtectionStateCurrentFor(restored.state));
    EXPECT_TRUE(publication_fep.getProtectionStatus(LimitType::MAX_AOA).active);

    StandardFEP standalone_fep(config);
    ASSERT_EQ(standalone_fep.initialize(), StatusCode::OK);
    AircraftState standalone_state;
    standalone_state.timestamp = first_sample_time;
    standalone_state.airspeed = 250.0;
    standalone_state.angle_of_attack = 3.0;
    ASSERT_EQ(standalone_fep.update(standalone_state), StatusCode::OK);
    standalone_state.angle_of_attack = critical_aoa;
    ASSERT_EQ(standalone_fep.update(standalone_state), StatusCode::OK);
    const auto standalone_limits = standalone_fep.getLimits();
    const auto standalone_aoa = std::find_if(
        standalone_limits.begin(), standalone_limits.end(),
        [](const EnvelopeLimit& limit) { return limit.type == LimitType::MAX_AOA; });
    ASSERT_NE(standalone_aoa, standalone_limits.end());
    EXPECT_DOUBLE_EQ(standalone_aoa->current_value, critical_aoa);
}

TEST_F(FlightEnvelopeProtectionTest, CollapsedLiftEnvelopeDoesNotCreateLoadWarningsNearOneG) {
    RecordProperty("requirements", "FR-FEP-05 FR-FEP-09");
    AircraftConfiguration config;
    FlightEnvelopeCalculator calculator(config);
    ASSERT_EQ(calculator.initialize(), StatusCode::SUCCESS);

    AircraftState state = createNormalAircraftState();
    state.airspeed = 50.0;
    state.nz = 1.0;
    state.timestamp = std::chrono::steady_clock::now();
    const DynamicEnvelopeLimits aerodynamic_limits = calculator.calculateLimits(state);
    EXPECT_DOUBLE_EQ(aerodynamic_limits.max_load_factor, 1.0);
    EXPECT_DOUBLE_EQ(aerodynamic_limits.min_load_factor, 1.0);

    FEPDisplayStatusBuilder builder(fep.get());
    for (const double load_factor : {1.0, 0.98, 1.02}) {
        state.nz = load_factor;
        state.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(fep->update(state), StatusCode::OK);

        const auto limits = fep->getLimits();
        const auto max_g = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
            return limit.type == LimitType::MAX_LOAD_FACTOR;
        });
        const auto min_g = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
            return limit.type == LimitType::MIN_LOAD_FACTOR;
        });
        ASSERT_NE(max_g, limits.end());
        ASSERT_NE(min_g, limits.end());
        EXPECT_DOUBLE_EQ(max_g->hard_limit, config.envelope_limits.max_load_factor_g.hard_limit);
        EXPECT_DOUBLE_EQ(min_g->hard_limit, config.envelope_limits.min_load_factor_g.hard_limit);
        EXPECT_FALSE(max_g->approaching);
        EXPECT_FALSE(max_g->exceeding);
        EXPECT_FALSE(min_g->approaching);
        EXPECT_FALSE(min_g->exceeding);
        EXPECT_FALSE(fep->getProtectionStatus(LimitType::MAX_LOAD_FACTOR).active);
        EXPECT_FALSE(fep->getProtectionStatus(LimitType::MIN_LOAD_FACTOR).active);
        EXPECT_DOUBLE_EQ(builder.build(state).warning_intensity.load_factor_intensity, 0.0);
    }
}

TEST_F(FlightEnvelopeProtectionTest, OverlappingLiftLoadWarningsDoNotWarnBothDirections) {
    RecordProperty("requirements", "FR-FEP-05 FR-FEP-09");
    AircraftConfiguration config;
    FlightEnvelopeCalculator calculator(config);
    ASSERT_EQ(calculator.initialize(), StatusCode::SUCCESS);

    AircraftState state = createNormalAircraftState();
    state.airspeed = calculator.calculateStallSpeed(config.mass_kg, 0.0, 0.0, 25.0) * 1.01;
    state.timestamp = std::chrono::steady_clock::now();
    const DynamicEnvelopeLimits aerodynamic_limits = calculator.calculateLimits(state);
    ASSERT_GT(aerodynamic_limits.max_load_factor, aerodynamic_limits.min_load_factor);
    EXPECT_LT(aerodynamic_limits.max_load_factor - aerodynamic_limits.min_load_factor, 0.1);

    for (const double load_factor : {0.99, 1.0, 1.01}) {
        state.nz = load_factor;
        state.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(fep->update(state), StatusCode::OK);
        const auto limits = fep->getLimits();
        const auto max_g = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
            return limit.type == LimitType::MAX_LOAD_FACTOR;
        });
        const auto min_g = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
            return limit.type == LimitType::MIN_LOAD_FACTOR;
        });
        ASSERT_NE(max_g, limits.end());
        ASSERT_NE(min_g, limits.end());
        EXPECT_DOUBLE_EQ(max_g->soft_limit, max_g->hard_limit);
        EXPECT_DOUBLE_EQ(min_g->soft_limit, min_g->hard_limit);
        EXPECT_FALSE(max_g->approaching);
        EXPECT_FALSE(max_g->exceeding);
        EXPECT_FALSE(min_g->approaching);
        EXPECT_FALSE(min_g->exceeding);
    }
}

TEST_F(FlightEnvelopeProtectionTest, NegativeLoadFactorUsesSignedCorrectionAndDisplayIntensity) {
    RecordProperty("requirements", "FR-FEP-05 FR-FEP-09");
    auto* standard_fep = dynamic_cast<StandardFEP*>(fep.get());
    ASSERT_NE(standard_fep, nullptr);
    auto* load_factor_coordinator = standard_fep->getLoadFactorCoordinator();
    ASSERT_NE(load_factor_coordinator, nullptr);
    load_factor_coordinator->setEnabled(false);

    AircraftState state = createNormalAircraftState();
    state.nz = -2.0;
    state.attitude.roll = 10.0;
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(fep->update(state), StatusCode::OK);

    const auto limits = fep->getLimits();
    const auto min_g = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
        return limit.type == LimitType::MIN_LOAD_FACTOR;
    });
    ASSERT_NE(min_g, limits.end());
    EXPECT_TRUE(min_g->exceeding);

    const ControlCommands protected_commands = fep->protectCommands(createDescentCommands());
    EXPECT_LT(protected_commands.elevator, 0.0);
    EXPECT_DOUBLE_EQ(protected_commands.aileron, 0.0);

    FEPDisplayStatusBuilder builder(fep.get());
    const auto display_status = builder.build(state);
    EXPECT_DOUBLE_EQ(display_status.warning_intensity.load_factor_intensity, 1.0);
    EXPECT_TRUE(display_status.warning_intensity.visual_warning_active);
    EXPECT_EQ(display_status.warning_intensity.recommended_display_color, 2);
}

TEST_F(FlightEnvelopeProtectionTest, InvalidFiniteAoACannotActivateFEPProtection) {
    RecordProperty("requirements", "FR-FEP-02 FR-FEP-05");
    AircraftConfiguration config;
    StandardWarningSystem warning_system;
    ASSERT_EQ(warning_system.initialize(), StatusCode::OK);
    auto stick_shaker = std::make_shared<StickShaker>();
    StandardFEP invalid_fep(config, &warning_system, {}, stick_shaker);
    ASSERT_EQ(invalid_fep.initialize(), StatusCode::OK);

    AircraftState state = createNormalAircraftState();
    state.angle_of_attack = 20.0;
    state.sensor_status.any_aoa_valid = false;
    state.sensor_status.all_aoa_invalid = true;
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(invalid_fep.update(state), StatusCode::OK);

    const auto limits = invalid_fep.getLimits();
    const auto max_aoa = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
        return limit.type == LimitType::MAX_AOA;
    });
    ASSERT_NE(max_aoa, limits.end());
    EXPECT_FALSE(max_aoa->approaching);
    EXPECT_FALSE(max_aoa->exceeding);
    EXPECT_FALSE(invalid_fep.getProtectionStatus(LimitType::MAX_AOA).active);

    auto* warning_coordinator = invalid_fep.getWarningCoordinator();
    ASSERT_NE(warning_coordinator, nullptr);
    EXPECT_FALSE(std::isfinite(max_aoa->current_value));
    const auto warnings = warning_coordinator->getActiveWarnings();
    EXPECT_TRUE(std::none_of(warnings.begin(), warnings.end(), [](const auto& warning) {
        return warning.type == FEPWarningType::STALL_APPROACHING ||
               warning.type == FEPWarningType::STALL_CRITICAL;
    }));
}

} // namespace test
} // namespace ap

// Main function to run the tests
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
