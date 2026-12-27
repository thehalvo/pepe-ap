/**
 * @file sps_autopilot_coordination_test.cpp
 * @brief Unit tests for FR-SP-06 autopilot coordination and override functionality
 *
 * @requirement [FR-SP-06] Coordinate with or temporarily override autopilot pitch commands
 *              to reduce angle of attack when stall protection triggers with autopilot active
 * @requirement [DR-SP-02] Stick pusher force limits to allow pilot override
 *
 * DAL: A (critical for stall safety)
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "stall_protection.h"
#include "ap_types.h"
#include "aircraft_configuration.h"
#include <memory>
#include <chrono>
#include <thread>

using namespace ap;
using ::testing::Return;
using ::testing::_;
using ::testing::AtLeast;

/**
 * @brief Mock autopilot interface for testing
 */
class MockAutopilotInterface : public IAutopilotInterface {
public:
    MOCK_METHOD(bool, isAutopilotEngaged, (), (const, override));
    MOCK_METHOD(AutopilotMode, getCurrentMode, (), (const, override));
    MOCK_METHOD(double, getAutopilotPitchCommand, (), (const, override));
    MOCK_METHOD(StatusCode, requestDisconnect, (AutopilotDisconnectReason), (override));
    MOCK_METHOD(StatusCode, notifyOverrideActivation, (SPSOverrideAuthority, double), (override));
    MOCK_METHOD(StatusCode, notifyOverrideDeactivation, (), (override));
    MOCK_METHOD(StatusCode, requestModeChange, (AutopilotMode, const std::string&), (override));
};

/**
 * @brief Test fixture for SPS autopilot coordination tests
 */
class SPSAutopilotCoordinationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        config_.stall_params.base_stall_aoa_deg = 15.0;
        config_.stall_params.warning_margin_deg = 5.0;
        config_.stall_params.protection_margin_deg = 3.0;
        config_.num_engines = 2;
        config_.mtow_lbs = 50000.0;

        // Create SPS instance
        sps_ = std::make_unique<StandardSPS>(config_, nullptr);
        ASSERT_EQ(sps_->initialize(), StatusCode::OK);

        // Create mock autopilot interface
        mock_autopilot_ = std::make_unique<MockAutopilotInterface>();
    }

    void TearDown() override {
        sps_.reset();
        mock_autopilot_.reset();
    }

    AircraftState createNormalState() {
        AircraftState state;
        state.angle_of_attack = 5.0;  // Well below stall
        state.airspeed = 200.0;
        state.altitude = 10000.0;
        state.pitch_rate = 0.0;
        state.attitude.pitch = 5.0;
        state.flap_position_deg = 0.0;
        state.gear_extended = false;
        state.vertical_speed = 0.0;
        state.weight_lbs = 40000.0;
        state.temperature_c = 15.0;
        state.load_factor_g = 1.0;
        state.bank_angle = 0.0;
        setMeasuredAoA(state, 5.0, state.timestamp);
        return state;
    }

    static void setMeasuredAoA(AircraftState& state, double angle_of_attack,
                               TimePoint sample_time) {
        state.timestamp = sample_time;
        state.angle_of_attack = angle_of_attack;
        auto& sensor_status = state.sensor_status;
        sensor_status.aoa_primary_valid = true;
        sensor_status.aoa_secondary_valid = true;
        sensor_status.aoa_tertiary_valid = false;
        sensor_status.aoa_primary_reading_available = true;
        sensor_status.aoa_secondary_reading_available = true;
        sensor_status.aoa_primary_sensor_id = "AOA_LEFT";
        sensor_status.aoa_secondary_sensor_id = "AOA_RIGHT";
        sensor_status.aoa_primary_deg = angle_of_attack;
        sensor_status.aoa_secondary_deg = angle_of_attack;
        sensor_status.aoa_primary_timestamp = sample_time;
        sensor_status.aoa_secondary_timestamp = sample_time;
        sensor_status.any_aoa_valid = true;
        sensor_status.all_aoa_invalid = false;
    }

    void updateWithQualifiedCriticalAoA(AircraftState state, double angle_of_attack = 16.0) {
        const auto second_sample_time = std::chrono::steady_clock::now() -
                                        std::chrono::milliseconds(20);
        const auto first_sample_time = second_sample_time -
                                       std::chrono::milliseconds(20);
        setMeasuredAoA(state, angle_of_attack, first_sample_time);
        ASSERT_EQ(sps_->update(state), StatusCode::OK);
        setMeasuredAoA(state, angle_of_attack, second_sample_time);
        ASSERT_EQ(sps_->update(state), StatusCode::OK);
    }

    AircraftState createApproachingStallState() {
        AircraftState state = createNormalState();
        state.airspeed = 130.0;
        setMeasuredAoA(state, 9.0, std::chrono::steady_clock::now());
        return state;
    }

    AircraftState createStallWarningState() {
        AircraftState state = createNormalState();
        state.airspeed = 120.0;
        setMeasuredAoA(state, 12.0, std::chrono::steady_clock::now());
        return state;
    }

    AircraftState createStallProtectionState() {
        AircraftState state = createNormalState();
        state.airspeed = 115.0;
        setMeasuredAoA(state, 14.0, std::chrono::steady_clock::now());
        return state;
    }

    AircraftConfiguration config_;
    std::unique_ptr<StandardSPS> sps_;
    std::unique_ptr<MockAutopilotInterface> mock_autopilot_;
};

// Test: Set autopilot interface
TEST_F(SPSAutopilotCoordinationTest, SetAutopilotInterface) {
    // Initially no interface
    auto state = sps_->getAutopilotCoordinationState();
    EXPECT_EQ(state.engagement_status, AutopilotEngagementStatus::DISENGAGED);

    // Set interface with engaged autopilot
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillOnce(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillOnce(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillOnce(Return(2.0));

    StatusCode status = sps_->setAutopilotInterface(mock_autopilot_.get());
    EXPECT_EQ(status, StatusCode::OK);

    state = sps_->getAutopilotCoordinationState();
    EXPECT_EQ(state.engagement_status, AutopilotEngagementStatus::ENGAGED);
    EXPECT_EQ(state.current_mode, AutopilotMode::ALTITUDE_HOLD);
}

// Test: Override authority based on SPS state
TEST_F(SPSAutopilotCoordinationTest, OverrideAuthorityNormalState) {
    // In normal state, no override authority
    AircraftState state = createNormalState();
    sps_->update(state);

    EXPECT_EQ(sps_->getOverrideAuthority(), SPSOverrideAuthority::NONE);
    EXPECT_FALSE(sps_->isAutopilotOverrideActive());
}

TEST_F(SPSAutopilotCoordinationTest, OverrideAuthorityApproachingStall) {
    // Set up autopilot interface
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(0.0));

    sps_->setAutopilotInterface(mock_autopilot_.get());

    // Transition to approaching stall
    AircraftState state = createApproachingStallState();
    sps_->update(state);

    // Should have pitch limiting authority
    EXPECT_EQ(sps_->getOverrideAuthority(), SPSOverrideAuthority::PITCH_LIMITING);
}

TEST_F(SPSAutopilotCoordinationTest, OverrideAuthorityStallWarning) {
    // Set up autopilot interface
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(0.0));
    EXPECT_CALL(*mock_autopilot_, notifyOverrideActivation(_, _))
        .WillRepeatedly(Return(StatusCode::OK));

    sps_->setAutopilotInterface(mock_autopilot_.get());

    // Transition to stall warning
    AircraftState state = createStallWarningState();
    sps_->update(state);

    // Warning annunciation and nose up limiting remain active without measured
    // critical AoA evidence.
    EXPECT_EQ(sps_->getOverrideAuthority(), SPSOverrideAuthority::PITCH_LIMITING);
    EXPECT_FALSE(sps_->isAutopilotOverrideActive());
}

TEST_F(SPSAutopilotCoordinationTest, OverrideAuthorityStallProtection) {
    // Set up autopilot interface
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(0.0));
    EXPECT_CALL(*mock_autopilot_, notifyOverrideActivation(_, _))
        .WillRepeatedly(Return(StatusCode::OK));

    sps_->setAutopilotInterface(mock_autopilot_.get());

    // Transition to stall protection
    AircraftState state = createStallProtectionState();
    sps_->update(state);

    // The protection margin alone does not establish sustained critical AoA.
    EXPECT_EQ(sps_->getOverrideAuthority(), SPSOverrideAuthority::PITCH_LIMITING);
    EXPECT_FALSE(sps_->isAutopilotOverrideActive());
}

TEST_F(SPSAutopilotCoordinationTest, CriticalAoARequiresTwoFreshSamplesBeforeOverride) {
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(0.0));
    EXPECT_CALL(*mock_autopilot_, requestDisconnect(_))
        .Times(1)
        .WillOnce(Return(StatusCode::OK));
    EXPECT_CALL(*mock_autopilot_, notifyOverrideActivation(_, _))
        .WillRepeatedly(Return(StatusCode::OK));

    sps_->setAutopilotInterface(mock_autopilot_.get());
    AircraftState state = createStallProtectionState();
    const auto second_sample_time = std::chrono::steady_clock::now() -
                                    std::chrono::milliseconds(20);
    const auto first_sample_time = second_sample_time -
                                   std::chrono::milliseconds(20);
    setMeasuredAoA(state, 16.0, first_sample_time);
    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    EXPECT_EQ(sps_->getState(), StallProtectionState::STALLED);
    EXPECT_EQ(sps_->getOverrideAuthority(), SPSOverrideAuthority::PITCH_LIMITING);
    EXPECT_FALSE(sps_->isAutopilotOverrideActive());
    EXPECT_FALSE(sps_->getStickPusherStatus().active);

    setMeasuredAoA(state, 16.0, second_sample_time);
    ASSERT_EQ(sps_->update(state), StatusCode::OK);
    EXPECT_EQ(sps_->getOverrideAuthority(), SPSOverrideAuthority::EMERGENCY_OVERRIDE);
    EXPECT_TRUE(sps_->isAutopilotOverrideActive());
    EXPECT_TRUE(sps_->getStickPusherStatus().active);
}

// Test: Autopilot disconnect request
TEST_F(SPSAutopilotCoordinationTest, RequestAutopilotDisconnect) {
    // Set up autopilot interface
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(0.0));
    EXPECT_CALL(*mock_autopilot_, requestDisconnect(AutopilotDisconnectReason::STICK_PUSHER_ACTIVE))
        .WillOnce(Return(StatusCode::OK));

    sps_->setAutopilotInterface(mock_autopilot_.get());

    // Request disconnect
    StatusCode status = sps_->requestAutopilotDisconnect(AutopilotDisconnectReason::STICK_PUSHER_ACTIVE);
    EXPECT_EQ(status, StatusCode::OK);

    auto state = sps_->getAutopilotCoordinationState();
    EXPECT_EQ(state.engagement_status, AutopilotEngagementStatus::DISCONNECT_REQUESTED);
    EXPECT_TRUE(state.disconnect_pending);
    EXPECT_EQ(state.disconnect_reason, AutopilotDisconnectReason::STICK_PUSHER_ACTIVE);
}

// Test: Autopilot disconnect confirmation timing
TEST_F(SPSAutopilotCoordinationTest, DisconnectTimingCompliance) {
    // Set up autopilot interface
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(0.0));
    EXPECT_CALL(*mock_autopilot_, requestDisconnect(_))
        .WillOnce(Return(StatusCode::OK));

    sps_->setAutopilotInterface(mock_autopilot_.get());
    sps_->requestAutopilotDisconnect(AutopilotDisconnectReason::STICK_PUSHER_ACTIVE);

    // Simulate quick disconnect confirmation (within 200ms)
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    sps_->handleAutopilotStatusUpdate(AutopilotEngagementStatus::DISENGAGED, AutopilotMode::NONE);

    auto state = sps_->getAutopilotCoordinationState();
    EXPECT_EQ(state.engagement_status, AutopilotEngagementStatus::DISCONNECT_CONFIRMED);
    EXPECT_FALSE(state.disconnect_pending);
    EXPECT_TRUE(state.disconnect_timing_compliant);
    EXPECT_LT(state.disconnect_response_time_ms, 200.0);
}

// Test: Elevator command modification during override
TEST_F(SPSAutopilotCoordinationTest, ElevatorCommandModification) {
    RecordProperty("requirements", "FR-SP-06");
    // Set up autopilot interface
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(0.0));
    EXPECT_CALL(*mock_autopilot_, notifyOverrideActivation(_, _))
        .WillRepeatedly(Return(StatusCode::OK));

    sps_->setAutopilotInterface(mock_autopilot_.get());

    // Enter the warning state. Corrective SPS elevator remains inhibited
    // until measured critical AoA is sustained.
    AircraftState state = createStallWarningState();
    sps_->update(state);
    ASSERT_EQ(sps_->getState(), StallProtectionState::STALL_WARNING);

    // Create commands with nose up pitch
    ControlCommands commands;
    commands.elevator = -0.5;  // Nose up
    commands.aileron = 0.0;
    commands.rudder = 0.0;
    commands.throttle = 0.6;

    // Protect commands
    ControlCommands protected_commands = sps_->protectCommands(commands);

    // Elevator should be modified towards nose down
    EXPECT_GT(protected_commands.elevator, commands.elevator);
    EXPECT_LT(protected_commands.elevator, 0.0);

    ControlCommands stronger_corrective_commands = commands;
    stronger_corrective_commands.elevator = 0.9;
    const ControlCommands stronger_protected_commands =
        sps_->protectCommands(stronger_corrective_commands);
    EXPECT_DOUBLE_EQ(stronger_protected_commands.elevator,
                     stronger_corrective_commands.elevator);
}

// Test: Autopilot status callback notification
TEST_F(SPSAutopilotCoordinationTest, AutopilotStatusCallback) {
    bool callback_called = false;
    AutopilotEngagementStatus received_status = AutopilotEngagementStatus::ENGAGED;
    AutopilotMode received_mode = AutopilotMode::ALTITUDE_HOLD;

    // Register callback
    StatusCode status = sps_->registerAutopilotStatusCallback(
        [&](AutopilotEngagementStatus s, AutopilotMode m) {
            callback_called = true;
            received_status = s;
            received_mode = m;
        });
    EXPECT_EQ(status, StatusCode::OK);

    // Trigger status update
    sps_->handleAutopilotStatusUpdate(AutopilotEngagementStatus::DISENGAGED, AutopilotMode::NONE);

    EXPECT_TRUE(callback_called);
    EXPECT_EQ(received_status, AutopilotEngagementStatus::DISENGAGED);
    EXPECT_EQ(received_mode, AutopilotMode::NONE);
}

// Test: Override deactivation when returning to normal
TEST_F(SPSAutopilotCoordinationTest, OverrideDeactivationOnRecovery) {
    // Set up autopilot interface
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(0.0));
    EXPECT_CALL(*mock_autopilot_, requestDisconnect(_))
        .WillOnce(Return(StatusCode::OK));
    EXPECT_CALL(*mock_autopilot_, notifyOverrideActivation(_, _))
        .WillRepeatedly(Return(StatusCode::OK));
    EXPECT_CALL(*mock_autopilot_, notifyOverrideDeactivation())
        .WillOnce(Return(StatusCode::OK));

    sps_->setAutopilotInterface(mock_autopilot_.get());

    // Enter sustained critical AoA and activate the full override.
    AircraftState warning_state = createStallProtectionState();
    updateWithQualifiedCriticalAoA(warning_state);
    EXPECT_TRUE(sps_->isAutopilotOverrideActive());

    // Return to normal state
    AircraftState normal_state = createNormalState();
    sps_->update(normal_state);
    EXPECT_FALSE(sps_->isAutopilotOverrideActive());
}

// Test: No override when autopilot not engaged
TEST_F(SPSAutopilotCoordinationTest, NoOverrideWhenAutopilotDisengaged) {
    // Set up autopilot interface as disengaged
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(false));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::NONE));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(0.0));

    sps_->setAutopilotInterface(mock_autopilot_.get());

    // Enter stall warning state
    AircraftState state = createStallWarningState();
    sps_->update(state);

    // Override authority is set but not active since AP is not engaged
    auto coord_state = sps_->getAutopilotCoordinationState();
    EXPECT_EQ(coord_state.engagement_status, AutopilotEngagementStatus::DISENGAGED);
}

// Test: Disconnect request without interface returns error
TEST_F(SPSAutopilotCoordinationTest, DisconnectWithoutInterface) {
    // No autopilot interface set
    StatusCode status = sps_->requestAutopilotDisconnect(AutopilotDisconnectReason::STICK_PUSHER_ACTIVE);
    EXPECT_EQ(status, StatusCode::NOT_INITIALIZED);
}

// Test: Coordination state metrics tracking
TEST_F(SPSAutopilotCoordinationTest, CoordinationMetricsTracking) {
    // Set up autopilot interface
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(0.0));
    EXPECT_CALL(*mock_autopilot_, requestDisconnect(_))
        .WillRepeatedly(Return(StatusCode::OK));
    EXPECT_CALL(*mock_autopilot_, notifyOverrideActivation(_, _))
        .WillRepeatedly(Return(StatusCode::OK));

    sps_->setAutopilotInterface(mock_autopilot_.get());

    // Trigger override activation with fresh sustained critical measurements.
    AircraftState state = createStallProtectionState();
    updateWithQualifiedCriticalAoA(state);

    // Request disconnect
    sps_->requestAutopilotDisconnect(AutopilotDisconnectReason::STICK_PUSHER_ACTIVE);

    auto coord_state = sps_->getAutopilotCoordinationState();
    EXPECT_GE(coord_state.override_activations, 1u);
    EXPECT_GE(coord_state.disconnect_requests, 1u);
}

// Test: Authority blend factor increases over time during override
TEST_F(SPSAutopilotCoordinationTest, AuthorityBlendFactorRamping) {
    // Set up autopilot interface
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(0.0));
    EXPECT_CALL(*mock_autopilot_, requestDisconnect(_))
        .WillOnce(Return(StatusCode::OK));
    EXPECT_CALL(*mock_autopilot_, notifyOverrideActivation(_, _))
        .WillRepeatedly(Return(StatusCode::OK));

    sps_->setAutopilotInterface(mock_autopilot_.get());

    // Enter sustained critical AoA before ramping full override authority.
    AircraftState state = createStallProtectionState();
    updateWithQualifiedCriticalAoA(state);

    double initial_blend = sps_->getAutopilotCoordinationState().authority_blend_factor;

    // Update several times
    for (int i = 0; i < 10; ++i) {
        setMeasuredAoA(state, 16.0, std::chrono::steady_clock::now());
        sps_->update(state);
    }

    double final_blend = sps_->getAutopilotCoordinationState().authority_blend_factor;

    // Blend factor should have increased
    EXPECT_GT(final_blend, initial_blend);
}

// Test: Full pitch control during stick pusher active
TEST_F(SPSAutopilotCoordinationTest, FullPitchControlDuringPusher) {
    RecordProperty("requirements", "FR-SP-06");
    // Set up autopilot interface
    EXPECT_CALL(*mock_autopilot_, isAutopilotEngaged())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_autopilot_, getCurrentMode())
        .WillRepeatedly(Return(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_CALL(*mock_autopilot_, getAutopilotPitchCommand())
        .WillRepeatedly(Return(-5.0));  // AP commanding nose up
    EXPECT_CALL(*mock_autopilot_, requestDisconnect(_))
        .WillOnce(Return(StatusCode::OK));
    EXPECT_CALL(*mock_autopilot_, notifyOverrideActivation(_, _))
        .WillRepeatedly(Return(StatusCode::OK));

    sps_->setAutopilotInterface(mock_autopilot_.get());

    // Enter sustained critical AoA and activate the pusher.
    AircraftState state = createStallProtectionState();
    updateWithQualifiedCriticalAoA(state);

    // Verify emergency pitch authority after sustained critical AoA.
    EXPECT_EQ(sps_->getOverrideAuthority(), SPSOverrideAuthority::EMERGENCY_OVERRIDE);

    // Commands should be fully controlled by SPS
    ControlCommands commands;
    commands.elevator = -0.8;  // Strong nose up from AP
    commands.aileron = 0.0;
    commands.rudder = 0.0;
    commands.throttle = 0.6;

    // Wait for blend factor to ramp up
    for (int i = 0; i < 20; ++i) {
        setMeasuredAoA(state, 16.0, std::chrono::steady_clock::now());
        sps_->update(state);
    }
    ASSERT_TRUE(sps_->getStickPusherStatus().active);

    ControlCommands protected_commands = sps_->protectCommands(commands);

    // Elevator should be commanded nose down by SPS
    EXPECT_GT(protected_commands.elevator, 0.0);

    ControlCommands stronger_corrective_commands = commands;
    stronger_corrective_commands.elevator = 0.9;
    const ControlCommands stronger_protected_commands =
        sps_->protectCommands(stronger_corrective_commands);
    EXPECT_GE(stronger_protected_commands.elevator,
              stronger_corrective_commands.elevator);
    EXPECT_LE(stronger_protected_commands.elevator, 1.0);
}
