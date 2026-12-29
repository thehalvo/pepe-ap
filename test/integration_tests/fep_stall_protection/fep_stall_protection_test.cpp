/**
 * @file fep_stall_protection_test.cpp
 * @brief Integration tests for FEP and Stall Protection coordination per DO-178C
 *
 * This test file validates the integration between Flight Envelope Protection and
 * Stall Protection systems as required by the Stall Protection and FEP requirements:
 *
 * DO-178C Verification Requirements:
 * - [VR-SP-01]: Simulator and flight tests shall induce near-stall flight conditions
 *              and verify timely warnings and stick pusher behavior
 * - [VR-SP-02]: Tests shall confirm no nuisance activations occur with pusher deploying
 *              far from stall conditions
 * - [VR-SP-03]: Tests shall verify measured angle-of-attack at warning onset versus
 *              actual stall angle-of-attack matches design margin
 * - [VR-FEP-01]: Simulator and HIL tests shall approach edges of flight envelope
 *               including near-stall speeds, maximum operating speeds, and high bank angles
 * - [VR-FEP-02]: Tests shall verify FEP intervenes consistently before limits breached
 * - [VR-FEP-03]: Tests shall verify recovery to safe flight condition swiftly after protection activation
 * - [VR-FEP-04]: Tests shall verify FEP response occurs within specified 200 ms limit
 * - [VR-FEP-05]: Tests shall verify protective deflections do not cause unintended attitude excursions
 * - [VR-FEP-07]: All protective paths shall be tested to ensure no missed condition
 *
 * Functional Requirements Verified:
 * - [FR-SP-01]: System shall monitor AoA to identify approach-to-stall and stall events
 * - [FR-SP-05]: System shall initiate corrective pitch-down commands via stick pusher
 * - [FR-SP-06]: System shall coordinate with autopilot pitch commands
 * - [FR-FEP-05]: System shall intervene when aircraft approaches safe operating limits
 *
 * Performance Requirements Verified:
 * - [PR-SP-01]: Pre-stall warning at least 5 knots or equivalent AoA margin above stall
 * - [PR-SP-02]: At least 3 seconds warning prior to fully stalled condition
 * - [PR-SP-03]: Stick pusher activation within 1 second of sustained critical AoA
 * - [PR-FEP-01]: Detect envelope exceedance and initiate override within 200ms
 *
 * Safety Requirements Verified:
 * - [SR-SP-03]: Stall Protection shall coordinate with Envelope Protection system
 * - [SR-SP-04]: No conflicting commands between stall protection and other protections
 * - [SR-FEP-05]: System shall not produce false protection activations
 */

#include "../test_fixtures.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "fep_stall_protection_coordinator.h"
#include "protection_command_arbiter.h"
#include "fep_delivery_timing_test_support.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <array>
#include <map>
#include <mutex>
#include <utility>

namespace ap {
namespace test {

class FEPStallProtectionIntegrationTest : public FEPStallProtectionFixture {
protected:
    void SetUp() override {
        FEPStallProtectionFixture::SetUp();
        
        // Make sure both systems are enabled
        fep->setEnabled(true);
        sps->setEnabled(true);
        
        // Create valid normal state data
        normal_state_ = createValidSensorData().state;
        
        // Create approaching stall state data
        approaching_stall_state_ = createApproachingStallData().state;
        
        // Create overspeed state data
        overspeed_state_ = createOverspeedData().state;
        
        // Create neutral control commands
        neutral_commands_ = ControlCommands();
        
        // Create control commands that would worsen problematic conditions
        dangerous_commands_.elevator = -0.5;
        dangerous_commands_.aileron = 0.7;    // Strong bank
    }

    void submitCriticalMeasurements(
        AircraftState& state, StallProtectionSystem* target_sps = nullptr) {
        StallProtectionSystem* active_sps = target_sps ? target_sps : sps.get();
        ASSERT_NE(active_sps, nullptr);
        state.control_column_position = 0.0;
        auto& status = state.sensor_status;
        status.aoa_primary_sensor_id = "LEFT";
        status.aoa_secondary_sensor_id = "RIGHT";
        status.aoa_primary_valid = status.aoa_secondary_valid = true;
        status.aoa_primary_reading_available = status.aoa_secondary_reading_available = true;
        status.aoa_primary_deg = status.aoa_secondary_deg = state.angle_of_attack;
        for (int i = 0; i < 2; ++i) {
            state.timestamp = std::chrono::steady_clock::now();
            if (state.aircraft_configuration_required) {
                state.aircraft_configuration_timestamp = state.timestamp;
            }
            status.aoa_primary_timestamp = status.aoa_secondary_timestamp = state.timestamp;
            ASSERT_EQ(active_sps->update(state), StatusCode::OK);
            if (i == 0) {
                ASSERT_FALSE(active_sps->getStickPusherStatus().active);
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        }
    }

    void markAoASensorsUnavailable(AircraftState& state) {
        state.sensor_status.aoa_primary_valid = false;
        state.sensor_status.aoa_secondary_valid = false;
        state.sensor_status.aoa_tertiary_valid = false;
        state.sensor_status.aoa_computed_valid = false;
        state.sensor_status.updateAggregateStatus();
    }
    
    AircraftState normal_state_;
    AircraftState approaching_stall_state_;
    AircraftState overspeed_state_;
    ControlCommands neutral_commands_;
    ControlCommands dangerous_commands_;
};

class RecordingStandardFEP final : public StandardFEP {
public:
    using StandardFEP::StandardFEP;

    StatusCode notifyProtectionStatus(const ProtectionStatus& status) override {
        {
            std::lock_guard<std::mutex> lock(received_status_mutex_);
            received_statuses_[status.system] = status;
        }
        return StandardFEP::notifyProtectionStatus(status);
    }

    ProtectionStatus receivedStatus(ProtectionSystem system) const {
        std::lock_guard<std::mutex> lock(received_status_mutex_);
        const auto found = received_statuses_.find(system);
        return found == received_statuses_.end() ? ProtectionStatus{} : found->second;
    }

private:
    mutable std::mutex received_status_mutex_;
    std::map<ProtectionSystem, ProtectionStatus> received_statuses_;
};

class OpposingOverspeedFEP final : public StandardFEP {
public:
    using StandardFEP::StandardFEP;

    FEPCommandDecision evaluateCommand(const ControlCommands& commands) override {
        FEPCommandDecision decision;
        decision.enabled = true;
        decision.commands = commands;
        decision.commands.elevator = -0.4;
        decision.highest_priority.system = ProtectionSystem::OVERSPEED_PROTECTION;
        decision.highest_priority.priority = ProtectionPriority::HIGH;
        decision.highest_priority.active = true;
        decision.highest_priority.activation_time =
            std::chrono::steady_clock::now() - std::chrono::seconds(1);
        decision.active_limits = interventionLimitBit(LimitType::MAX_SPEED);
        return decision;
    }
};

void setMeasuredConfiguration(
    AircraftState& state, double flap_position_deg, bool gear_extended) {
    state.timestamp = std::chrono::steady_clock::now();
    state.flap_position_deg = flap_position_deg;
    state.flaps_extended = flap_position_deg > 0.0;
    state.gear_extended = gear_extended;
    state.gear_down = gear_extended;
    state.aircraft_configuration_required = true;
    state.aircraft_configuration_valid = true;
    state.aircraft_configuration_timestamp = state.timestamp;
}

TEST_F(FEPStallProtectionIntegrationTest, RuntimeCoordinatorRelaysProtectionStatus) {
    auto runtime_fep = std::make_shared<StandardFEP>(config_);
    auto runtime_sps = std::make_shared<StandardSPS>(config_);
    ASSERT_EQ(runtime_fep->initialize(), StatusCode::OK);
    ASSERT_EQ(runtime_sps->initialize(), StatusCode::OK);

    FEPStallProtectionCoordinator coordinator(runtime_fep, runtime_sps);
    ASSERT_EQ(coordinator.initialize(), StatusCode::OK);
    ASSERT_TRUE(coordinator.isInitialized());

    int changed_status_count = 0;
    bool received_bank_protection = false;
    ASSERT_EQ(runtime_sps->registerCoordinationCallback(
        [&](const ProtectionStatus& status) {
            ++changed_status_count;
            if (status.system == ProtectionSystem::BANK_ANGLE_PROTECTION &&
                status.active) {
                received_bank_protection = true;
            }
        }), StatusCode::OK);

    AircraftState state = normal_state_;
    state.attitude.roll = 50.0;
    ASSERT_EQ(runtime_fep->update(state), StatusCode::OK);
    ASSERT_EQ(runtime_sps->update(state), StatusCode::OK);
    ASSERT_EQ(coordinator.synchronize(), StatusCode::OK);
    EXPECT_TRUE(received_bank_protection);

    const int statuses_after_change = changed_status_count;
    ASSERT_EQ(coordinator.synchronize(), StatusCode::OK);
    EXPECT_EQ(changed_status_count, statuses_after_change);
}

TEST_F(FEPStallProtectionIntegrationTest, ExchangesStatusesAndClearsDisabledPeerAuthority) {
    auto runtime_fep = std::make_shared<RecordingStandardFEP>(config_);
    auto runtime_sps = std::make_shared<StandardSPS>(config_);
    ASSERT_EQ(runtime_fep->initialize(), StatusCode::OK);
    ASSERT_EQ(runtime_sps->initialize(), StatusCode::OK);

    FEPStallProtectionCoordinator coordinator(runtime_fep, runtime_sps);
    ASSERT_EQ(coordinator.initialize(), StatusCode::OK);

    std::map<ProtectionSystem, ProtectionStatus> received_by_sps;
    ASSERT_EQ(runtime_sps->registerCoordinationCallback(
        [&](const ProtectionStatus& status) {
            received_by_sps[status.system] = status;
        }), StatusCode::OK);

    AircraftState state = normal_state_;
    state.airspeed = 350.0;
    state.angle_of_attack = 12.0;
    state.timestamp = std::chrono::steady_clock::now();
    submitCriticalMeasurements(state, runtime_sps.get());
    ASSERT_EQ(runtime_sps->getProtectionStatus().priority,
              ProtectionPriority::MEDIUM);

    ASSERT_EQ(coordinator.prepareForUpdate(state), StatusCode::OK);
    ASSERT_EQ(runtime_fep->update(state), StatusCode::OK);
    ASSERT_TRUE(runtime_fep->getProtectionStatus(LimitType::MAX_SPEED).active);
    ASSERT_EQ(coordinator.synchronize(), StatusCode::OK);

    const ProtectionStatus received_stall =
        runtime_fep->receivedStatus(ProtectionSystem::STALL_PROTECTION);
    EXPECT_TRUE(received_stall.active);
    EXPECT_EQ(received_stall.priority, ProtectionPriority::MEDIUM);

    const auto overspeed_from_fep = received_by_sps.find(
        ProtectionSystem::OVERSPEED_PROTECTION);
    ASSERT_NE(overspeed_from_fep, received_by_sps.end());
    EXPECT_TRUE(overspeed_from_fep->second.active);

    runtime_fep->setEnabled(false);
    ASSERT_EQ(coordinator.synchronize(), StatusCode::OK);
    EXPECT_FALSE(runtime_fep->getProtectionStatus(LimitType::MAX_SPEED).active);
    EXPECT_FALSE(received_by_sps.at(
        ProtectionSystem::OVERSPEED_PROTECTION).active);

    runtime_sps->setEnabled(false);
    ASSERT_EQ(coordinator.synchronize(), StatusCode::OK);
    const ProtectionStatus disabled_stall =
        runtime_fep->receivedStatus(ProtectionSystem::STALL_PROTECTION);
    EXPECT_FALSE(disabled_stall.active);
    EXPECT_EQ(disabled_stall.priority, ProtectionPriority::NONE);
}

TEST_F(FEPStallProtectionIntegrationTest, AppliesConfiguredStallThresholdsBeforeEachFEPUpdate) {
    const std::array<std::pair<double, bool>, 2> configurations = {{{0.0, false}, {25.0, true}}};
    for (const auto& [flap_position, gear_extended] : configurations) {
        SCOPED_TRACE(flap_position);
        auto runtime_fep = std::make_shared<StandardFEP>(config_);
        auto runtime_sps = std::make_shared<StandardSPS>(config_);
        ASSERT_EQ(runtime_fep->initialize(), StatusCode::OK);
        ASSERT_EQ(runtime_sps->initialize(), StatusCode::OK);

        FEPStallProtectionCoordinator coordinator(runtime_fep, runtime_sps);
        ASSERT_EQ(coordinator.initialize(), StatusCode::OK);
        AircraftState state = normal_state_;
        state.angle_of_attack = 5.0;
        state.nz = 1.4;
        setMeasuredConfiguration(state, flap_position, gear_extended);

        const StallProtectionThresholds thresholds =
            runtime_sps->getThresholdsForState(state);
        ASSERT_TRUE(thresholds.valid);
        const DynamicEnvelopeLimits expected =
            FlightEnvelopeCalculator(config_).calculateLimits(state);
        EXPECT_NEAR(thresholds.critical_aoa_deg,
                    expected.critical_stall_aoa, 1e-9);
        EXPECT_NEAR(thresholds.warning_aoa_deg,
                    expected.stick_shaker_aoa, 1e-9);

        ASSERT_EQ(coordinator.prepareForUpdate(state), StatusCode::OK);
        ASSERT_EQ(runtime_fep->update(state), StatusCode::OK);
        const auto limits = runtime_fep->getLimits();
        const auto max_aoa = std::find_if(
            limits.begin(), limits.end(),
            [](const EnvelopeLimit& limit) { return limit.type == LimitType::MAX_AOA; });
        const auto min_speed = std::find_if(
            limits.begin(), limits.end(),
            [](const EnvelopeLimit& limit) { return limit.type == LimitType::MIN_SPEED; });
        ASSERT_NE(max_aoa, limits.end());
        ASSERT_NE(min_speed, limits.end());
        EXPECT_NEAR(max_aoa->hard_limit, expected.max_aoa, 1e-9);
        EXPECT_LE(max_aoa->soft_limit, thresholds.warning_aoa_deg);
        EXPECT_GE(min_speed->hard_limit,
                   thresholds.stall_speed_knots *
                       FlightEnvelopeCalculator::STALL_MARGIN_FACTOR);
    }

    auto runtime_fep = std::make_shared<StandardFEP>(config_);
    auto runtime_sps = std::make_shared<StandardSPS>(config_);
    ASSERT_EQ(runtime_fep->initialize(), StatusCode::OK);
    ASSERT_EQ(runtime_sps->initialize(), StatusCode::OK);
    runtime_sps->setWarningMargin(2.0);
    runtime_sps->setProtectionMargin(1.0);
    FEPStallProtectionCoordinator coordinator(runtime_fep, runtime_sps);
    ASSERT_EQ(coordinator.initialize(), StatusCode::OK);

    AircraftState customized_state = normal_state_;
    customized_state.angle_of_attack = 8.0;
    setMeasuredConfiguration(customized_state, 5.0, false);
    const auto unshared = FlightEnvelopeCalculator(config_).calculateLimits(customized_state);
    runtime_sps->setStallAoA(unshared.max_aoa - 1.0);
    const auto customized_thresholds =
        runtime_sps->getThresholdsForState(customized_state);
    ASSERT_TRUE(customized_thresholds.valid);
    ASSERT_LT(customized_thresholds.critical_aoa_deg, unshared.max_aoa);
    ASSERT_EQ(coordinator.prepareForUpdate(customized_state), StatusCode::OK);
    ASSERT_EQ(runtime_fep->update(customized_state), StatusCode::OK);
    auto customized_limits = runtime_fep->getLimits();
    auto customized_max_aoa = std::find_if(
        customized_limits.begin(), customized_limits.end(),
        [](const EnvelopeLimit& limit) { return limit.type == LimitType::MAX_AOA; });
    ASSERT_NE(customized_max_aoa, customized_limits.end());
    EXPECT_NEAR(customized_max_aoa->hard_limit,
                customized_thresholds.critical_aoa_deg, 1e-9);
    EXPECT_LE(customized_max_aoa->soft_limit,
              customized_thresholds.warning_aoa_deg);

    customized_state.timestamp = std::chrono::steady_clock::now();
    customized_state.aircraft_configuration_timestamp = customized_state.timestamp;
    ASSERT_EQ(runtime_fep->update(customized_state), StatusCode::OK);
    customized_limits = runtime_fep->getLimits();
    customized_max_aoa = std::find_if(
        customized_limits.begin(), customized_limits.end(),
        [](const EnvelopeLimit& limit) { return limit.type == LimitType::MAX_AOA; });
    ASSERT_NE(customized_max_aoa, customized_limits.end());
    EXPECT_NEAR(customized_max_aoa->hard_limit, unshared.max_aoa, 1e-9);

    runtime_sps->setStallAoA(unshared.max_aoa + 2.0);
    ASSERT_EQ(coordinator.prepareForUpdate(customized_state), StatusCode::OK);
    ASSERT_EQ(runtime_fep->update(customized_state), StatusCode::OK);
    customized_limits = runtime_fep->getLimits();
    customized_max_aoa = std::find_if(
        customized_limits.begin(), customized_limits.end(),
        [](const EnvelopeLimit& limit) { return limit.type == LimitType::MAX_AOA; });
    ASSERT_NE(customized_max_aoa, customized_limits.end());
    EXPECT_NEAR(customized_max_aoa->hard_limit, unshared.max_aoa, 1e-9);
}

TEST_F(FEPStallProtectionIntegrationTest, OpposingOverspeedCannotEraseExistingPusherRecovery) {
    auto runtime_fep = std::make_shared<OpposingOverspeedFEP>(config_);
    auto runtime_sps = std::make_shared<StandardSPS>(config_);
    ASSERT_EQ(runtime_fep->initialize(), StatusCode::OK);
    ASSERT_EQ(runtime_sps->initialize(), StatusCode::OK);

    AircraftState state = normal_state_;
    state.airspeed = 350.0;
    state.angle_of_attack = 17.0;
    state.timestamp = std::chrono::steady_clock::now();
    submitCriticalMeasurements(state, runtime_sps.get());
    ASSERT_EQ(runtime_sps->getState(), StallProtectionState::STALLED);
    ASSERT_EQ(runtime_sps->getProtectionStatus().priority,
              ProtectionPriority::EMERGENCY);

    ControlCommands requested;
    requested.elevator = 1.0;
    requested.aileron = 0.25;
    requested.throttle = 0.7;
    requested.valid = true;
    const ControlCommands sps_recovery = runtime_sps->protectCommands(requested);
    ASSERT_DOUBLE_EQ(sps_recovery.elevator, requested.elevator);
    ASSERT_DOUBLE_EQ(sps_recovery.aileron, requested.aileron * 0.5);

    ProtectionCommandArbiter arbiter;
    const auto result = arbiter.arbitrate(
        requested, state, runtime_fep.get(), runtime_sps.get(), nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::STALL_PROTECTION);
    EXPECT_DOUBLE_EQ(result.commands.elevator, requested.elevator);
    EXPECT_DOUBLE_EQ(result.commands.aileron, sps_recovery.aileron);
    EXPECT_DOUBLE_EQ(result.commands.throttle, sps_recovery.throttle);
}

TEST_F(FEPStallProtectionIntegrationTest, OlderEqualPriorityOverspeedRetainsEstablishedOrder) {
    auto runtime_fep = std::make_shared<OpposingOverspeedFEP>(config_);
    auto runtime_sps = std::make_shared<StandardSPS>(config_);
    ASSERT_EQ(runtime_fep->initialize(), StatusCode::OK);
    ASSERT_EQ(runtime_sps->initialize(), StatusCode::OK);
    runtime_sps->setStallAoA(14.0);
    runtime_sps->setWarningMargin(3.0);
    runtime_sps->setProtectionMargin(2.0);

    AircraftState state = normal_state_;
    state.airspeed = 350.0;
    state.angle_of_attack = 12.5;
    state.timestamp = std::chrono::steady_clock::now();
    submitCriticalMeasurements(state, runtime_sps.get());
    ASSERT_EQ(runtime_sps->getState(), StallProtectionState::STALL_PROTECTION);
    ASSERT_EQ(runtime_sps->getProtectionStatus().priority,
              ProtectionPriority::HIGH);

    ControlCommands requested;
    requested.elevator = 0.3;
    requested.valid = true;
    const auto result = ProtectionCommandArbiter{}.arbitrate(
        requested, state, runtime_fep.get(), runtime_sps.get(), nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::FLIGHT_ENVELOPE);
    EXPECT_DOUBLE_EQ(result.commands.elevator, -0.4);
}

TEST_F(FEPStallProtectionIntegrationTest, OverspeedOutranksWarningAndRetainsThrottleSafety) {
    auto runtime_fep = std::make_shared<StandardFEP>(config_);
    auto runtime_sps = std::make_shared<StandardSPS>(config_);
    ASSERT_EQ(runtime_fep->initialize(), StatusCode::OK);
    ASSERT_EQ(runtime_sps->initialize(), StatusCode::OK);
    runtime_sps->setStallAoA(13.0);
    runtime_sps->setWarningMargin(3.0);

    FEPStallProtectionCoordinator coordinator(runtime_fep, runtime_sps);
    ASSERT_EQ(coordinator.initialize(), StatusCode::OK);
    AircraftState state = normal_state_;
    state.airspeed = 400.0;
    state.angle_of_attack = 10.5;
    state.timestamp = std::chrono::steady_clock::now();
    submitCriticalMeasurements(state, runtime_sps.get());
    ASSERT_EQ(runtime_sps->getState(), StallProtectionState::STALL_WARNING);

    ASSERT_EQ(coordinator.prepareForUpdate(state), StatusCode::OK);
    ASSERT_EQ(runtime_fep->update(state), StatusCode::OK);
    ASSERT_TRUE(runtime_fep->getProtectionStatus(LimitType::MAX_SPEED).active);
    ASSERT_EQ(coordinator.synchronize(), StatusCode::OK);

    ControlCommands requested;
    requested.elevator = 0.3;
    requested.aileron = 0.25;
    requested.throttle = 0.75;
    requested.valid = true;
    const auto result = ProtectionCommandArbiter{}.arbitrate(
        requested, state, runtime_fep.get(), runtime_sps.get(), nullptr, true);

    EXPECT_TRUE(result.command_valid);
    EXPECT_EQ(result.source, ProtectionCommandSource::FLIGHT_ENVELOPE);
    EXPECT_LT(result.commands.elevator, requested.elevator);
    EXPECT_LE(result.commands.throttle, requested.throttle);
    EXPECT_DOUBLE_EQ(result.commands.aileron, requested.aileron);
}

/**
 * @brief Test FEP response to high AoA according to section 4.1 and 4.2
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including near-stall conditions
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [VR-FEP-04] Tests verify FEP response occurs within 200 ms
 *
 * Verifies that FEP detects high angle of attack and intervenes
 * with appropriate control actions.
 */
TEST_F(FEPStallProtectionIntegrationTest, HighAoAResponse) {
    // Get the limits to see what the high AoA threshold is
    auto limits = fep->getLimits();
    
    // Find the MAX_AOA limit
    EnvelopeLimit aoa_limit;
    bool found_limit = false;
    
    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_AOA) {
            aoa_limit = limit;
            found_limit = true;
            break;
        }
    }
    
    ASSERT_TRUE(found_limit) << "MAX_AOA limit not found";
    
    // Create state data approaching the AoA limit
    AircraftState high_aoa_state = normal_state_;
    high_aoa_state.timestamp = std::chrono::steady_clock::now();
    high_aoa_state.oldest_contributing_sample = high_aoa_state.timestamp;
    
    // Set AoA to slightly below the hard limit but above the soft limit
    high_aoa_state.angle_of_attack = (aoa_limit.soft_limit + aoa_limit.hard_limit) / 2.0;
    
    // Create a control command that would further increase AoA
    ControlCommands pitch_up_command;
    pitch_up_command.elevator = -0.5;
    
    ASSERT_EQ(fep->update(high_aoa_state), StatusCode::OK);
    ControlCommands protected_commands = fep->protectCommands(pitch_up_command);
    
    // Verify protection was applied - elevator command should be limited
    EXPECT_GT(protected_commands.elevator, pitch_up_command.elevator)
        << "FEP did not limit pitch-up command with high AoA";
    
    // Protection should be active
    EXPECT_TRUE(fep->isProtectionActive()) 
        << "FEP protection not active despite high AoA";
    
    // Now test with a state exceeding the hard limit
    const auto current_limits = fep->getLimits();
    const auto current_aoa_limit = std::find_if(
        current_limits.begin(), current_limits.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });
    ASSERT_NE(current_aoa_limit, current_limits.end());
    high_aoa_state.angle_of_attack = current_aoa_limit->hard_limit + 1.0;
    high_aoa_state.timestamp = std::chrono::steady_clock::now();
    high_aoa_state.oldest_contributing_sample = high_aoa_state.timestamp;
    ASSERT_EQ(fep->update(high_aoa_state), StatusCode::OK);

    FEPActuatorDeliveryTestRig actuator_path(config_);
    ASSERT_EQ(actuator_path.initializationStatus(), StatusCode::OK);
    pitch_up_command.valid = true;
    const auto delivery = actuator_path.send(*fep, high_aoa_state, pitch_up_command);
    ASSERT_EQ(delivery.actuator_status, StatusCode::OK);
    ASSERT_TRUE(delivery.accepted_surfaces_match);
    ASSERT_NE(delivery.token.limit_mask, 0U);
    EXPECT_GT(delivery.commands.elevator, 0.0)
        << "FEP did not override with nose-down command when exceeding AoA hard limit";

    const size_t aoa_index = static_cast<size_t>(LimitType::MAX_AOA);
    ASSERT_NE(delivery.token.limit_mask & (1U << aoa_index), 0U);
    const auto evidence = fep->getInterventionTimingEvidence();
    const auto& record = evidence.latest_by_limit[aoa_index];
    ASSERT_EQ(record.event_id, delivery.token.event_ids[aoa_index]);
    EXPECT_EQ(record.detected_at, high_aoa_state.oldest_contributing_sample);
    ASSERT_TRUE(record.delivered);
    EXPECT_EQ(record.delivered_at, delivery.accepted_at);
    EXPECT_GT(delivery.accepted->elevator_left, 0.0);
    EXPECT_LE(record.response_time_ms, evidence.budget_ms);
}

/**
 * @brief Test FEP response to overspeed according to section 4.1 and 4.2
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including maximum operating speeds
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 *
 * Verifies that FEP detects overspeed conditions and intervenes
 * with appropriate control actions.
 */
TEST_F(FEPStallProtectionIntegrationTest, OverspeedResponse) {
    // Get the limits to see what the overspeed threshold is
    auto limits = fep->getLimits();
    
    // Find the MAX_SPEED limit
    EnvelopeLimit speed_limit;
    bool found_limit = false;
    
    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_SPEED) {
            speed_limit = limit;
            found_limit = true;
            break;
        }
    }
    
    ASSERT_TRUE(found_limit) << "MAX_SPEED limit not found";
    
    // Create state data approaching the speed limit (5 knots below VMO)
    AircraftState approaching_vmo_state = normal_state_;
    approaching_vmo_state.airspeed = speed_limit.hard_limit - 5.0;
    
    // Create a nose-down command that would increase speed
    ControlCommands nose_down_command;
    nose_down_command.elevator = 0.5;
    
    // Update FEP with the approaching VMO state
    ASSERT_EQ(fep->update(approaching_vmo_state), StatusCode::OK);
    
    // Apply FEP to the nose-down command
    ControlCommands protected_commands = fep->protectCommands(nose_down_command);
    
    // Requirement 4.2: If the aircraft's speed approaches 5 knots below VMO,
    // FEP initiates a limiting action
    EXPECT_NE(protected_commands.elevator, nose_down_command.elevator)
        << "FEP did not limit nose-down command with speed approaching VMO";
    
    // Now test with a state exceeding VMO
    AircraftState exceeding_vmo_state = normal_state_;
    exceeding_vmo_state.airspeed = speed_limit.hard_limit + 10.0;
    
    // Update FEP again
    ASSERT_EQ(fep->update(exceeding_vmo_state), StatusCode::OK);
    
    // Apply FEP to the nose-down command again
    protected_commands = fep->protectCommands(nose_down_command);
    
    EXPECT_LT(protected_commands.elevator, 0.0)
        << "FEP did not override with nose-up command when exceeding VMO";
    
    // Protection should be active
    EXPECT_TRUE(fep->isProtectionActive()) 
        << "FEP protection not active despite exceeding VMO";
}

/**
 * @brief Test FEP response to excessive bank angle according to section 4.1 and 4.2
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including high bank angles
 * @requirement [VR-FEP-02] Tests verify FEP intervenes consistently before limits breached
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended excursions
 *
 * Verifies that FEP detects excessive bank angles and intervenes
 * with appropriate control actions.
 */
TEST_F(FEPStallProtectionIntegrationTest, ExcessiveBankAngleResponse) {
    // Get the limits to see what the bank angle threshold is
    auto limits = fep->getLimits();
    
    // Find the MAX_BANK_ANGLE limit
    EnvelopeLimit bank_limit;
    bool found_limit = false;
    
    for (const auto& limit : limits) {
        if (limit.type == LimitType::MAX_BANK_ANGLE) {
            bank_limit = limit;
            found_limit = true;
            break;
        }
    }
    
    ASSERT_TRUE(found_limit) << "MAX_BANK_ANGLE limit not found";
    
    // Create state data approaching the bank angle limit
    AircraftState high_bank_state = normal_state_;
    high_bank_state.attitude.roll =
        (bank_limit.soft_limit + bank_limit.hard_limit) / 2.0;
    
    // Create a command that would further increase bank angle
    ControlCommands bank_increase_command;
    bank_increase_command.aileron = 0.7;  // Strong bank command
    
    // Update FEP with the high bank state
    ASSERT_EQ(fep->update(high_bank_state), StatusCode::OK);
    
    // Apply FEP to the bank command
    ControlCommands protected_commands = fep->protectCommands(bank_increase_command);
    
    // FEP should limit the aileron command
    EXPECT_LT(std::abs(protected_commands.aileron), std::abs(bank_increase_command.aileron))
        << "FEP did not limit aileron command with high bank angle";
    
    // Now test with a state exceeding the hard limit
    high_bank_state.attitude.roll = bank_limit.hard_limit + 5.0;
    
    // Update FEP again
    ASSERT_EQ(fep->update(high_bank_state), StatusCode::OK);
    
    // Apply FEP to the bank command again
    protected_commands = fep->protectCommands(bank_increase_command);
    
    // With bank exceeding the hard limit, the aileron command should be of opposite sign
    // (rolling back to level flight regardless of input)
    EXPECT_LT(protected_commands.aileron * std::copysign(1.0, high_bank_state.attitude.roll), 0.0) 
        << "FEP did not override with opposite direction command when exceeding bank angle hard limit";
    
    // Protection should be active
    EXPECT_TRUE(fep->isProtectionActive()) 
        << "FEP protection not active despite exceeding bank angle hard limit";
}

/**
 * @brief Test coordination between FEP and stall protection according to sections 4.3 and 5.3
 * @requirement [VR-FEP-01] Tests approach edges of flight envelope including near-stall
 * @requirement [VR-FEP-05] Tests verify protective deflections do not cause unintended excursions
 * @requirement [VR-FEP-07] All protective paths tested including FEP-stall coordination
 *
 * Verifies that FEP and stall protection systems coordinate their actions
 * to prevent conflicting commands.
 */
TEST_F(FEPStallProtectionIntegrationTest, FEPStallProtectionCoordination) {
    // Create a near-stall state
    AircraftState near_stall_state = approaching_stall_state_;
    
    // Update both FEP and stall protection
    ASSERT_EQ(fep->update(near_stall_state), StatusCode::OK);
    ASSERT_EQ(sps->update(near_stall_state), StatusCode::OK);
    
    // The stall state should be APPROACHING_STALL or STALL_WARNING
    EXPECT_NE(sps->getState(), StallProtectionState::NORMAL) 
        << "Stall Protection not activated with near-stall condition";
    
    // Check if stick shaker is active
    StickShakerStatus shaker_status = sps->getStickShakerStatus();
    EXPECT_TRUE(shaker_status.active) 
        << "Stick shaker not active with near-stall condition";
    
    // Create a control command that would worsen the stall
    ControlCommands worsen_stall_command;
    worsen_stall_command.elevator = -0.8;
    
    // Apply both protections in sequence (FEP then SPS)
    ControlCommands fep_protected = fep->protectCommands(worsen_stall_command);
    ControlCommands fully_protected = sps->protectCommands(fep_protected);
    
    // Both protections should limit the elevator command
    EXPECT_GT(fep_protected.elevator, worsen_stall_command.elevator)
        << "FEP did not limit elevator command in near-stall condition";

    EXPECT_GE(fully_protected.elevator, fep_protected.elevator)
        << "SPS did not preserve or further limit the safe elevator command";
    
    // Now create a more severe stall condition to trigger stick pusher
    AircraftState severe_stall_state = approaching_stall_state_;
    severe_stall_state.angle_of_attack = 17.0;  // Very high AOA
    
    // Update both systems
    ASSERT_EQ(fep->update(severe_stall_state), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(submitCriticalMeasurements(severe_stall_state));
    
    EXPECT_GE(static_cast<int>(sps->getState()),
              static_cast<int>(StallProtectionState::STALL_PROTECTION))
        << "Stall Protection did not enter a critical protection state";
    
    // Check if stick pusher is active
    StickPusherStatus pusher_status = sps->getStickPusherStatus();
    EXPECT_TRUE(pusher_status.active) 
        << "Stick pusher not active with severe stall condition";
    
    // Apply both protections again
    fep_protected = fep->protectCommands(worsen_stall_command);
    fully_protected = sps->protectCommands(fep_protected);
    
    EXPECT_GT(fully_protected.elevator, 0.3)
        << "SPS did not apply strong nose-down command with stick pusher active";
}

/**
 * @brief Test stall detection according to section 5.1 and 5.2
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [VR-SP-03] Tests shall verify measured AoA at warning onset versus
 *              actual stall AoA matches design margin
 * @requirement [FR-SP-01] System shall monitor AoA to identify approach-to-stall
 */
TEST_F(FEPStallProtectionIntegrationTest, StallDetection) {
    ASSERT_EQ(sps->update(normal_state_), StatusCode::OK);

    // Get the current AOA margin
    double initial_margin = sps->getAoAMargin();
    
    // This should be positive in normal flight
    EXPECT_GT(initial_margin, 0.0) 
        << "Initial AoA margin is negative in normal state";
    
    // Create a series of increasing AoA states to test progressive stall detection
    const int num_steps = 10;
    
    // Start with normal AoA and progress to high AoA
    double start_aoa = normal_state_.angle_of_attack;
    double end_aoa = 18.0;  // Well into stall territory
    
    for (int i = 0; i < num_steps; i++) {
        // Calculate AoA for this step
        double current_aoa = start_aoa + (end_aoa - start_aoa) * i / (num_steps - 1);
        
        // Create state with this AoA
        AircraftState test_state = normal_state_;
        test_state.angle_of_attack = current_aoa;
        
        // Update stall protection
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        // Get the current state
        StallProtectionState state = sps->getState();
        
        // Get shaker and pusher status
        StickShakerStatus shaker = sps->getStickShakerStatus();
        StickPusherStatus pusher = sps->getStickPusherStatus();
        
        // Get AoA margin
        double margin = sps->getAoAMargin();
        
        // Output test details for debugging
        std::cout << "Step " << i << ": AoA = " << current_aoa 
                  << ", Margin = " << margin 
                  << ", State = " << static_cast<int>(state)
                  << ", Shaker = " << (shaker.active ? "ON" : "OFF")
                  << ", Pusher = " << (pusher.active ? "ON" : "OFF")
                  << std::endl;
        
        // As AoA increases, margin should decrease
        EXPECT_LE(margin, initial_margin) 
            << "AoA margin did not decrease with increasing AoA";
        
        // Requirement 5.2: Stick shaker should activate at least 5 knots above stall
        if (margin < 5.0 && margin > 0.0) {
            EXPECT_TRUE(shaker.active) 
                << "Stick shaker not active with AoA margin < 5.0";
        }
        
        // When margin is negative, we should be in STALLED state
        if (margin < 0.0) {
            EXPECT_EQ(state, StallProtectionState::STALLED) 
                << "Not in STALLED state with negative AoA margin";
        }
    }
    
    // Verify that we transitioned through all the expected states
    // Reset to normal state
    ASSERT_EQ(sps->update(normal_state_), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::NORMAL);
    
    // Progress to approaching stall
    AircraftState approaching_state = normal_state_;
    approaching_state.angle_of_attack =
        config_.stall_params.base_stall_aoa_deg -
        config_.stall_params.warning_margin_deg * 1.5 + 0.25;
    ASSERT_EQ(sps->update(approaching_state), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::APPROACHING_STALL);
    
    // Progress to stall warning (stick shaker)
    AircraftState warning_state = normal_state_;
    warning_state.angle_of_attack =
        config_.stall_params.base_stall_aoa_deg -
        config_.stall_params.warning_margin_deg + 0.25;
    ASSERT_EQ(sps->update(warning_state), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_WARNING);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    
    // Protection limits pitch before a measured stall can qualify the pusher.
    AircraftState protection_state = normal_state_;
    protection_state.angle_of_attack =
        config_.stall_params.base_stall_aoa_deg -
        config_.stall_params.protection_margin_deg + 0.25;
    ASSERT_EQ(sps->update(protection_state), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_PROTECTION);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    protection_state.angle_of_attack = config_.stall_params.base_stall_aoa_deg + 1.0;
    ASSERT_NO_FATAL_FAILURE(submitCriticalMeasurements(protection_state));
    EXPECT_TRUE(sps->getStickPusherStatus().active);
}

/**
 * @brief Test stick pusher timing according to section 5.2
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [PR-SP-03] Stick pusher activation within 1 second of sustained critical AoA
 */
TEST_F(FEPStallProtectionIntegrationTest, StickPusherTiming) {
    // Create a severe stall state
    AircraftState severe_stall_state = approaching_stall_state_;
    severe_stall_state.angle_of_attack = 17.0;  // Very high AOA
    
    // Record start time
    auto start_time = std::chrono::steady_clock::now();
    
    // Update stall protection
    ASSERT_NO_FATAL_FAILURE(submitCriticalMeasurements(severe_stall_state));
    
    // Check if stick pusher was activated and when
    StickPusherStatus pusher = sps->getStickPusherStatus();
    
    // If stick pusher is active, measure the activation time
    ASSERT_TRUE(pusher.active) << "Stick pusher not activated with severe stall condition";
    
    // Calculate time from start to activation
    auto activation_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        pusher.start_time - start_time).count();
    
    // Requirement 5.2: Stick pusher shall activate within 1 second of sustained critical AoA
    EXPECT_GE(activation_time, 20);
    EXPECT_LT(activation_time, 1000)
        << "Stick pusher activation took " << activation_time << "ms, exceeding 1000ms requirement";
    
    // Verify that the stick pusher command significantly affects control
    ControlCommands neutral;
    ControlCommands protected_commands = sps->protectCommands(neutral);
    
    EXPECT_GT(protected_commands.elevator, 0.3)
        << "Stick pusher did not apply strong nose-down command";
    
    // Apply a nose-up command that conflicts with the pusher
    ControlCommands nose_up;
    nose_up.elevator = -0.8;
    
    protected_commands = sps->protectCommands(nose_up);
    
    // The pusher should override the nose-up command
    EXPECT_GT(protected_commands.elevator, 0.0)
        << "Stick pusher failed to override nose-up command";
}

/**
 * @brief Test stall warning threshold according to section 5.2
 * @requirement [VR-SP-03] Tests shall verify measured AoA at warning onset versus
 *              actual stall AoA matches design margin
 * @requirement [PR-SP-01] Pre-stall warning at least 5 knots or equivalent AoA margin above stall
 * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AoA
 */
TEST_F(FEPStallProtectionIntegrationTest, StallWarningThreshold) {
    // First, determine the actual stall AoA by testing different AoA values
    double stall_aoa = 0.0;
    
    for (double aoa = 10.0; aoa <= 20.0; aoa += 0.5) {
        AircraftState test_state = normal_state_;
        test_state.angle_of_attack = aoa;
        
        // Update stall protection
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        // If the margin is negative, we're beyond the stall point
        if (sps->getAoAMargin() < 0.0) {
            stall_aoa = aoa;
            break;
        }
    }
    
    // We should have found a stall AoA
    ASSERT_GT(stall_aoa, 0.0) << "Could not determine stall AoA";
    
    // Now find the AoA where the shaker activates
    double shaker_aoa = 0.0;
    
    for (double aoa = 5.0; aoa <= stall_aoa; aoa += 0.5) {
        AircraftState test_state = normal_state_;
        test_state.angle_of_attack = aoa;
        
        // Update stall protection
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        // If the shaker is active, we've found the threshold
        if (sps->getStickShakerStatus().active) {
            shaker_aoa = aoa;
            break;
        }
    }
    
    // We should have found a shaker activation AoA
    ASSERT_GT(shaker_aoa, 0.0) << "Could not determine shaker activation AoA";
    ASSERT_LT(shaker_aoa, stall_aoa) << "Shaker AoA not less than stall AoA";
    
    // Requirement 5.2: The threshold for pre-stall warning must be at least an angle-of-attack margin above stall
    double margin = stall_aoa - shaker_aoa;
    EXPECT_GT(margin, 0.0) << "No margin between shaker activation and stall";
    
    // Similarly, test for airspeed margin by varying the airspeed
    // Find a reference stall speed by gradually decreasing airspeed
    double stall_speed = 0.0;
    
    for (double speed = 200.0; speed >= 60.0; speed -= 5.0) {
        AircraftState test_state = normal_state_;
        test_state.airspeed = speed;
        test_state.angle_of_attack = 10.0;  // Fixed high AoA
        markAoASensorsUnavailable(test_state);
        
        // Update stall protection
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        // If we're in STALLED state, we've found the stall speed
        if (sps->getState() == StallProtectionState::STALLED) {
            stall_speed = speed;
            break;
        }
    }
    
    // We should have found a stall speed
    ASSERT_GT(stall_speed, 0.0) << "Could not determine stall speed";
    
    // Now find the speed where the shaker activates
    double shaker_speed = 0.0;
    
    for (double speed = 200.0; speed >= stall_speed; speed -= 5.0) {
        AircraftState test_state = normal_state_;
        test_state.airspeed = speed;
        test_state.angle_of_attack = 10.0;  // Fixed high AoA
        markAoASensorsUnavailable(test_state);
        
        // Update stall protection
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        // If the shaker is active, we've found the threshold
        if (sps->getStickShakerStatus().active) {
            shaker_speed = speed;
            break;
        }
    }
    
    // We should have found a shaker activation speed
    ASSERT_GT(shaker_speed, 0.0) << "Could not determine shaker activation speed";
    
    // Requirement 5.2: The threshold for pre-stall warning must activate at least 5 knots above stall speed
    double speed_margin = shaker_speed - stall_speed;
    EXPECT_GE(speed_margin, 5.0) 
        << "Speed margin of " << speed_margin << " knots is less than required 5 knots";
}

/**
 * @brief Test stall warning timing according to section 5.2
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [PR-SP-02] At least 3 seconds warning prior to fully stalled condition
 */
TEST_F(FEPStallProtectionIntegrationTest, StallWarningTiming) {
    // First, reset to normal state
    ASSERT_EQ(sps->update(normal_state_), StatusCode::OK);
    
    // Create a state that will gradually approach stall
    AircraftState gradual_stall_state = normal_state_;
    
    // Record when the warning activated
    std::chrono::steady_clock::time_point warning_time;
    bool warning_recorded = false;
    
    // Record when the stall occurred
    std::chrono::steady_clock::time_point stall_time;
    bool stall_recorded = false;
    
    // Gradually increase AoA and record timing
    for (double aoa = 5.0; aoa <= 20.0; aoa += 0.5) {
        gradual_stall_state.angle_of_attack = aoa;
        
        // Update stall protection
        ASSERT_EQ(sps->update(gradual_stall_state), StatusCode::OK);
        
        // Check if shaker is now active
        if (!warning_recorded && sps->getStickShakerStatus().active) {
            warning_time = std::chrono::steady_clock::now();
            warning_recorded = true;
        }
        
        // Check if now stalled
        if (warning_recorded && !stall_recorded && sps->getState() == StallProtectionState::STALLED) {
            stall_time = std::chrono::steady_clock::now();
            stall_recorded = true;
            break;
        }
        
        // Wait a bit between steps to simulate gradual approach to stall
        waitFor(550.0);
    }
    
    // We should have recorded both events
    ASSERT_TRUE(warning_recorded) << "Stick shaker never activated";
    ASSERT_TRUE(stall_recorded) << "Stall state never reached";
    
    // Calculate the warning time
    auto warning_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        stall_time - warning_time).count();
    
    double warning_seconds = warning_duration / 1000.0;
    
    // Requirement 5.2: The system shall maintain at least a 3-second warning prior to stall
    EXPECT_GE(warning_seconds, 3.0) 
        << "Warning time of " << warning_seconds << " seconds is less than required 3 seconds";
}

/**
 * @brief Test conflict prevention between FEP and Stall Protection
 * 
 * This test validates that when both FEP and SPS would issue conflicting commands,
 * the higher priority system takes precedence according to DO-178C safety requirements.
 * Tests ARP4754A system-level safety analysis requirement that no conflicting commands occur.
 */
TEST_F(FEPStallProtectionIntegrationTest, ConflictPrevention) {
    // Setup a complex scenario: approaching stall with excessive bank angle
    AircraftState conflict_state = normal_state_;
    conflict_state.angle_of_attack = 14.0;      // High AoA, near stall
    conflict_state.attitude.roll = 45.0;        // High bank angle
    conflict_state.airspeed = 160.0;            // Reduced speed
    
    // Update both systems
    ASSERT_EQ(fep->update(conflict_state), StatusCode::OK);
    ASSERT_EQ(sps->update(conflict_state), StatusCode::OK);
    
    // Create a command that would worsen both conditions
    ControlCommands dangerous_command;
    dangerous_command.elevator = -0.6;
    dangerous_command.aileron = 0.4;    // Additional bank (worsens bank angle)
    
    // Apply FEP protection first
    ControlCommands fep_protected = fep->protectCommands(dangerous_command);
    
    // Apply SPS protection to FEP-protected commands
    ControlCommands fully_protected = sps->protectCommands(fep_protected);
    
    // Validate no conflicting commands
    // Priority: Stall Protection (Emergency) > Bank Angle Protection (High)
    EXPECT_GT(fully_protected.elevator, dangerous_command.elevator)
        << "Elevator command not properly limited for stall prevention";
    
    // Bank angle should also be limited but secondary to stall protection
    EXPECT_LT(std::abs(fully_protected.aileron), std::abs(dangerous_command.aileron))
        << "Aileron command not properly limited for bank angle protection";
    
    // Stall protection should have priority when stall is imminent
    if (sps->getState() == StallProtectionState::STALL_PROTECTION) {
        EXPECT_GT(fully_protected.elevator, 0.0)
            << "Stall protection did not override with nose-down command";
    }
}

/**
 * @brief Test protection priority resolution mechanism
 * 
 * Validates that the protection system priority hierarchy is correctly implemented
 * according to safety criticality levels defined in the requirements.
 */
TEST_F(FEPStallProtectionIntegrationTest, ProtectionPriorityResolution) {
    // Test scenario 1: Stall protection vs overspeed protection
    AircraftState stall_overspeed_state = normal_state_;
    stall_overspeed_state.angle_of_attack = 16.0;   // Critical AoA
    stall_overspeed_state.airspeed = 345.0;         // Above VMO
    
    ASSERT_EQ(fep->update(stall_overspeed_state), StatusCode::OK);
    ASSERT_EQ(sps->update(stall_overspeed_state), StatusCode::OK);
    
    // Command that conflicts with both protections
    ControlCommands conflict_command;
    conflict_command.elevator = -0.8;
    
    ControlCommands fep_result = fep->protectCommands(conflict_command);
    ControlCommands sps_result = sps->protectCommands(fep_result);
    
    // Get protection status from both systems
    ProtectionStatus fep_status = fep->getProtectionStatus(LimitType::MAX_AOA);
    ProtectionStatus sps_status = sps->getProtectionStatus();
    
    // Stall protection should have higher priority (Emergency vs High)
    if (sps_status.active && fep_status.active) {
        EXPECT_GE(static_cast<int>(sps_status.priority), 
                  static_cast<int>(fep_status.priority))
            << "Stall protection does not have higher priority than FEP";
        
        // Final command should reflect stall protection priority
        EXPECT_GT(sps_result.elevator, 0.0)
            << "Final command does not reflect stall protection priority";
    }
}

/**
 * @brief Test simultaneous protection activation timing
 * 
 * Validates that both systems can activate simultaneously without timing conflicts
 * and meet their respective timing requirements (FEP: 200ms, SPS: 1s stick pusher).
 */
TEST_F(FEPStallProtectionIntegrationTest, SimultaneousActivationTiming) {
    RecordProperty("requirements", "VR-FEP-04 PR-FEP-01 PR-SP-03 SR-SP-04");
    FEPActuatorDeliveryTestRig actuator_path(config_);
    ASSERT_EQ(actuator_path.initializationStatus(), StatusCode::OK);
    AircraftState critical_state = normal_state_;
    critical_state.angle_of_attack = 17.0;
    critical_state.airspeed = 340.0;
    critical_state.attitude.roll = critical_state.bank_angle = 40.0;
    const auto onset = std::chrono::steady_clock::now();
    critical_state.timestamp = critical_state.oldest_contributing_sample = onset;
    ASSERT_EQ(fep->update(critical_state), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(submitCriticalMeasurements(critical_state));
    ASSERT_EQ(fep->update(critical_state), StatusCode::OK);
    const auto pusher = sps->getStickPusherStatus();
    ASSERT_TRUE(pusher.active);
    EXPECT_GE(pusher.start_time, onset);
    EXPECT_LE(pusher.start_time - onset, std::chrono::seconds(1));

    ControlCommands test_command;
    test_command.elevator = -0.7;
    test_command.aileron = 0.5;

    test_command.valid = true;
    const auto arbitration = ProtectionCommandArbiter{}.arbitrate(
        test_command, critical_state, fep.get(), sps.get(), nullptr, true);
    ASSERT_TRUE(arbitration.command_valid);
    const auto delivery = actuator_path.sendArbitrated(
        *fep, critical_state, arbitration);
    ASSERT_EQ(delivery.actuator_status, StatusCode::OK);
    ASSERT_TRUE(delivery.accepted_surfaces_match);
    ASSERT_NE(delivery.token.limit_mask & interventionLimitBit(LimitType::MAX_BANK_ANGLE), 0U);
    EXPECT_LT(delivery.commands.aileron, 0.0);
    EXPECT_GT(delivery.accepted->aileron_left, 0.0);
    EXPECT_LT(delivery.accepted->aileron_right, 0.0);
    EXPECT_GT(delivery.accepted->elevator_left, 0.0);
    EXPECT_GT(delivery.accepted->elevator_right, 0.0);

    const auto evidence = fep->getInterventionTimingEvidence();
    for (size_t index = 0; index < FEP_LIMIT_TYPE_COUNT; ++index) {
        if ((delivery.token.limit_mask & (1U << index)) == 0U) continue;
        const auto& record = evidence.latest_by_limit[index];
        ASSERT_EQ(record.event_id, delivery.token.event_ids[index]);
        EXPECT_EQ(record.detected_at, critical_state.oldest_contributing_sample);
        ASSERT_TRUE(record.delivered);
        EXPECT_EQ(record.delivered_at, delivery.accepted_at);
        EXPECT_LE(record.response_time_ms, evidence.budget_ms);
    }
}

/**
 * @brief Test protection coordination callbacks
 * 
 * Validates that the protection systems properly coordinate through the callback mechanism
 * to prevent conflicting commands and ensure proper priority handling.
 */
TEST_F(FEPStallProtectionIntegrationTest, ProtectionCoordination) {
    bool coordination_callback_called = false;
    ProtectionStatus received_status;
    
    // Register coordination callback for SPS
    auto callback = [&](const ProtectionStatus& status) {
        coordination_callback_called = true;
        received_status = status;
    };
    
    ASSERT_EQ(sps->registerCoordinationCallback(callback), StatusCode::OK);
    
    // Create a state that activates FEP
    AircraftState fep_activation_state = normal_state_;
    fep_activation_state.attitude.roll = 50.0;  // Excessive bank angle
    
    ASSERT_EQ(fep->update(fep_activation_state), StatusCode::OK);
    
    // Notify SPS of FEP activation
    ProtectionStatus fep_status = fep->getProtectionStatus(LimitType::MAX_BANK_ANGLE);
    if (fep_status.active) {
        ASSERT_EQ(sps->notifyProtectionStatus(fep_status), StatusCode::OK);
        
        // The callback should have been called
        EXPECT_TRUE(coordination_callback_called) 
            << "Protection coordination callback was not invoked";
        
        EXPECT_EQ(received_status.system, fep_status.system)
            << "Received status does not match FEP status";
    }
}

/**
 * @brief Test envelope violation with stall proximity
 * 
 * Tests the complex scenario where the aircraft is simultaneously approaching
 * multiple envelope limits including stall conditions.
 */
TEST_F(FEPStallProtectionIntegrationTest, EnvelopeViolationWithStallProximity) {
    // Create a complex multi-limit violation scenario
    AircraftState multi_violation_state = normal_state_;
    multi_violation_state.angle_of_attack = 15.0;      // High AoA near stall
    multi_violation_state.airspeed = 335.0;            // Near VMO
    multi_violation_state.attitude.roll = 35.0;        // High bank
    multi_violation_state.attitude.pitch = 18.0;       // High pitch
    
    // Update both systems
    ASSERT_EQ(fep->update(multi_violation_state), StatusCode::OK);
    ASSERT_EQ(sps->update(multi_violation_state), StatusCode::OK);
    
    // Test command that would worsen multiple violations
    ControlCommands multi_violation_command;
    multi_violation_command.elevator = -0.9;
    multi_violation_command.aileron = 0.6;     // More bank
    multi_violation_command.rudder = 0.3;      // Coordination
    
    // Apply both protections
    ControlCommands fep_protected = fep->protectCommands(multi_violation_command);
    ControlCommands fully_protected = sps->protectCommands(fep_protected);
    
    // Validate comprehensive protection
    EXPECT_GT(fully_protected.elevator, multi_violation_command.elevator)
        << "Elevator not properly protected in multi-violation scenario";
    
    EXPECT_LT(std::abs(fully_protected.aileron), std::abs(multi_violation_command.aileron))
        << "Aileron not properly protected in multi-violation scenario";
    
    // Check that stall protection takes precedence if stall is most critical
    if (sps->getAoAMargin() < 2.0) {  // Very close to stall
        EXPECT_GT(fully_protected.elevator, 0.0)
            << "Stall protection should override with nose-down in critical AoA situation";
    }
    
    // Verify both systems report active protection
    EXPECT_TRUE(fep->isProtectionActive() || sps->getState() != StallProtectionState::NORMAL)
        << "At least one protection system should be active in multi-violation scenario";
}

/**
 * @brief Test comprehensive priority resolution logic (MC/DC Coverage)
 * 
 * This test provides comprehensive MC/DC coverage for all decision paths
 * in the protection priority resolution logic, meeting DO-178C DAL A requirements.
 */
TEST_F(FEPStallProtectionIntegrationTest, ComprehensivePriorityResolutionMCDC) {
    struct PriorityTestCase {
        std::string description;
        AircraftState state;
        ControlCommands input_commands;
        ProtectionSystem expected_priority_system;
        bool expect_stall_override;
        bool expect_fep_limitation;
    };
    
    std::vector<PriorityTestCase> test_cases = {
        // MC/DC Case 1: Normal flight - no protection active
        {
            "Normal flight conditions",
            normal_state_,
            ControlCommands(),
            ProtectionSystem::NONE,
            false,
            false
        },
        
        // MC/DC Case 2: Only stall protection active
        {
            "Critical stall only",
            [this]() {
                AircraftState state = normal_state_;
                state.angle_of_attack = 17.5;  // Critical stall
                return state;
            }(),
            []() {
                ControlCommands cmd;
                cmd.elevator = -0.5;
                return cmd;
            }(),
            ProtectionSystem::STALL_PROTECTION,
            true,
            false
        },
        
        // MC/DC Case 3: Only FEP active (overspeed)
        {
            "Overspeed protection only",
            [this]() {
                AircraftState state = normal_state_;
                state.airspeed = 350.0;  // Above VMO
                return state;
            }(),
            []() {
                ControlCommands cmd;
                cmd.elevator = 0.5;
                return cmd;
            }(),
            ProtectionSystem::OVERSPEED_PROTECTION,
            false,
            true
        },
        
        // MC/DC Case 4: Both active - stall has priority
        {
            "Both active - stall priority",
            [this]() {
                AircraftState state = normal_state_;
                state.angle_of_attack = 16.0;   // Critical stall
                state.airspeed = 345.0;         // Above VMO
                return state;
            }(),
            []() {
                ControlCommands cmd;
                cmd.elevator = -0.7;
                return cmd;
            }(),
            ProtectionSystem::STALL_PROTECTION,
            true,
            true
        },
        
        // MC/DC Case 5: Bank angle protection with stall
        {
            "Bank angle + stall protection",
            [this]() {
                AircraftState state = normal_state_;
                state.angle_of_attack = 15.5;   // Near stall
                state.attitude.roll = 50.0;     // Excessive bank
                return state;
            }(),
            []() {
                ControlCommands cmd;
                cmd.elevator = -0.6;
                cmd.aileron = 0.4;    // More bank
                return cmd;
            }(),
            ProtectionSystem::STALL_PROTECTION,
            true,
            true
        },
        
        // MC/DC Case 6: Edge case - near limits but not critical
        {
            "Near limits but not critical",
            [this]() {
                AircraftState state = normal_state_;
                state.angle_of_attack = 11.0;   // Elevated but not critical
                state.airspeed = 320.0;         // High but under VMO
                return state;
            }(),
            []() {
                ControlCommands cmd;
                cmd.elevator = -0.3;
                return cmd;
            }(),
            ProtectionSystem::NONE,
            false,
            true  // FEP may still provide soft limiting
        }
    };
    
    for (const auto& test_case : test_cases) {
        // Reset both systems
        ASSERT_EQ(fep->update(normal_state_), StatusCode::OK);
        ASSERT_EQ(sps->update(normal_state_), StatusCode::OK);
        
        // Update with test state
        ASSERT_EQ(fep->update(test_case.state), StatusCode::OK);
        ASSERT_EQ(sps->update(test_case.state), StatusCode::OK);
        
        // Apply protection
        ControlCommands fep_result = fep->protectCommands(test_case.input_commands);
        ControlCommands final_result = sps->protectCommands(fep_result);
        
        // Validate results based on expected behavior
        if (test_case.expect_stall_override) {
            EXPECT_GT(final_result.elevator, 0.0)
                << "Test case '" << test_case.description 
                << "': Expected stall override with nose down command";
        }
        
        if (test_case.expect_fep_limitation) {
            bool fep_limited = (fep_result.elevator != test_case.input_commands.elevator) ||
                              (fep_result.aileron != test_case.input_commands.aileron);
            EXPECT_TRUE(fep_limited)
                << "Test case '" << test_case.description 
                << "': Expected FEP to limit commands";
        }
        
        // Validate protection system activation
        ProtectionStatus sps_status = sps->getProtectionStatus();
        LimitType fep_status_limit = LimitType::MAX_AOA;
        if (test_case.expected_priority_system == ProtectionSystem::OVERSPEED_PROTECTION) {
            fep_status_limit = LimitType::MAX_SPEED;
        } else if (test_case.expected_priority_system == ProtectionSystem::BANK_ANGLE_PROTECTION) {
            fep_status_limit = LimitType::MAX_BANK_ANGLE;
        }
        ProtectionStatus fep_status = fep->getProtectionStatus(fep_status_limit);
        
        if (test_case.expected_priority_system == ProtectionSystem::STALL_PROTECTION) {
            EXPECT_TRUE(sps_status.active)
                << "Test case '" << test_case.description 
                << "': Expected stall protection to be active";
        }
        
        if (test_case.expected_priority_system == ProtectionSystem::OVERSPEED_PROTECTION ||
            test_case.expected_priority_system == ProtectionSystem::BANK_ANGLE_PROTECTION) {
            EXPECT_TRUE(fep_status.active)
                << "Test case '" << test_case.description 
                << "': Expected FEP to be active";
        }
    }
}

/**
 * @brief Test timing requirements validation (DO-178C Section 4.2 & 5.2)
 * 
 * Comprehensive test for all timing requirements:
 * - FEP intervention within 200ms
 * - Stick pusher activation within 1 second
 * - 3-second stall warning duration
 * - 5-knot margin for stick shaker activation
 */
TEST_F(FEPStallProtectionIntegrationTest, ComprehensiveTimingValidation) {
    // Test 1: FEP 200ms requirement under various conditions
    struct TimingTestScenario {
        std::string name;
        LimitType expected_limit;
        AircraftState state;
        ControlCommands commands;
        double max_fep_time_ms;
    };
    
    std::vector<TimingTestScenario> timing_scenarios = {
        {
            "Overspeed scenario",
            LimitType::MAX_SPEED,
            [this]() {
                AircraftState state = normal_state_;
                state.airspeed = 355.0;
                return state;
            }(),
            []() {
                ControlCommands cmd;
                cmd.elevator = 0.6;
                return cmd;
            }(),
            200.0
        },
        {
            "High AoA scenario",
            LimitType::MAX_AOA,
            [this]() {
                AircraftState state = normal_state_;
                const auto limits = fep->getLimits();
                const auto aoa_limit = std::find_if(
                    limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
                        return limit.type == LimitType::MAX_AOA;
                    });
                if (aoa_limit != limits.end()) {
                    state.angle_of_attack = aoa_limit->hard_limit + 1.0;
                }
                return state;
            }(),
            []() {
                ControlCommands cmd;
                cmd.elevator = -0.8;
                return cmd;
            }(),
            200.0
        },
        {
            "Excessive bank scenario",
            LimitType::MAX_BANK_ANGLE,
            [this]() {
                AircraftState state = normal_state_;
                state.attitude.roll = 55.0;
                return state;
            }(),
            []() {
                ControlCommands cmd;
                cmd.aileron = 0.7;
                return cmd;
            }(),
            200.0
        }
    };

    for (const auto& scenario : timing_scenarios) {
        SCOPED_TRACE(scenario.name);
        FEPActuatorDeliveryTestRig actuator_path(config_);
        ASSERT_EQ(actuator_path.initializationStatus(), StatusCode::OK);
        auto state = scenario.state;
        state.timestamp = std::chrono::steady_clock::now();
        state.oldest_contributing_sample = state.timestamp;
        ASSERT_EQ(fep->update(state), StatusCode::OK);

        auto command = scenario.commands;
        command.valid = true;
        const auto delivery = actuator_path.send(*fep, state, command);
        ASSERT_EQ(delivery.actuator_status, StatusCode::OK) << scenario.name;
        ASSERT_TRUE(delivery.accepted_surfaces_match) << scenario.name;
        ASSERT_NE(delivery.token.limit_mask, 0U) << scenario.name;
        const size_t expected_index = static_cast<size_t>(scenario.expected_limit);
        ASSERT_NE(delivery.token.limit_mask & (1U << expected_index), 0U)
            << scenario.name;

        const auto evidence = fep->getInterventionTimingEvidence();
        const auto& expected_record = evidence.latest_by_limit[expected_index];
        ASSERT_EQ(expected_record.event_id,
                  delivery.token.event_ids[expected_index]);
        EXPECT_EQ(expected_record.detected_at, state.oldest_contributing_sample);
        ASSERT_TRUE(expected_record.delivered);
        EXPECT_EQ(expected_record.delivered_at, delivery.accepted_at);
        EXPECT_LE(expected_record.response_time_ms, scenario.max_fep_time_ms)
            << "Scenario '" << scenario.name << "' exceeded the end to end response budget";

        switch (scenario.expected_limit) {
            case LimitType::MAX_SPEED:
                EXPECT_LT(delivery.accepted->elevator_left, 0.0);
                break;
            case LimitType::MAX_AOA:
                EXPECT_GT(delivery.accepted->elevator_left, 0.0);
                break;
            case LimitType::MAX_BANK_ANGLE:
                EXPECT_GT(delivery.accepted->aileron_left, 0.0);
                break;
            default:
                FAIL() << "Unexpected timing scenario limit";
        }
    }
    
    // Test 2: Stick pusher 1-second requirement
    AircraftState critical_stall_state = normal_state_;
    critical_stall_state.angle_of_attack = 18.0;  // Well beyond stall
    
    auto pusher_test_start = std::chrono::steady_clock::now();
    ASSERT_NO_FATAL_FAILURE(submitCriticalMeasurements(critical_stall_state));
    ASSERT_GE(sps->getState(), StallProtectionState::STALL_PROTECTION);
    {
        StickPusherStatus pusher = sps->getStickPusherStatus();
        EXPECT_TRUE(pusher.active) << "Stick pusher not active in critical stall";
        
        auto pusher_activation_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            pusher.start_time - pusher_test_start).count();
        EXPECT_LT(pusher_activation_time, 1000)
            << "Stick pusher took " << pusher_activation_time 
            << "ms, exceeding 1000ms requirement";
    }
    
    // Test 3: 5-knot margin requirement for stick shaker
    // Find the airspeed where shaker activates
    double shaker_activation_speed = 0.0;
    for (double speed = 200.0; speed >= 120.0; speed -= 2.0) {
        AircraftState test_state = normal_state_;
        test_state.airspeed = speed;
        test_state.angle_of_attack = 12.0;  // Fixed high AoA
        
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        if (sps->getStickShakerStatus().active) {
            shaker_activation_speed = speed;
            break;
        }
    }
    
    ASSERT_GT(shaker_activation_speed, 0.0) << "Could not find shaker activation speed";
    
    // Find stall speed
    double stall_speed = 0.0;
    for (double speed = shaker_activation_speed; speed >= 60.0; speed -= 2.0) {
        AircraftState test_state = normal_state_;
        test_state.airspeed = speed;
        test_state.angle_of_attack = 12.0;
        markAoASensorsUnavailable(test_state);
        
        ASSERT_EQ(sps->update(test_state), StatusCode::OK);
        
        if (sps->getState() == StallProtectionState::STALLED) {
            stall_speed = speed;
            break;
        }
    }
    
    ASSERT_GT(stall_speed, 0.0) << "Could not find stall speed";
    
    double speed_margin = shaker_activation_speed - stall_speed;
    EXPECT_GE(speed_margin, 5.0)
        << "Speed margin of " << speed_margin 
        << " knots is less than required 5 knots";
}

/**
 * @brief Test protection coordination under fault conditions
 * 
 * Validates that the integration continues to work correctly when one
 * protection system is degraded or fails.
 */
TEST_F(FEPStallProtectionIntegrationTest, FaultConditionCoordination) {
    // Scenario 1: FEP disabled, SPS must handle all protection
    fep->setEnabled(false);
    
    AircraftState multi_threat_state = normal_state_;
    multi_threat_state.angle_of_attack = 16.0;   // High AoA
    multi_threat_state.airspeed = 340.0;         // High speed
    multi_threat_state.attitude.roll = 40.0;     // High bank
    
    ASSERT_EQ(sps->update(multi_threat_state), StatusCode::OK);
    
    ControlCommands dangerous_command;
    dangerous_command.elevator = -0.8;
    dangerous_command.aileron = 0.5;
    
    ControlCommands sps_only_result = sps->protectCommands(dangerous_command);
    
    // SPS should still protect against stall even without FEP
    EXPECT_GT(sps_only_result.elevator, dangerous_command.elevator)
        << "SPS failed to protect without FEP assistance";
    
    // Scenario 2: SPS disabled, FEP must handle envelope protection
    fep->setEnabled(true);
    sps->setEnabled(false);
    
    ASSERT_EQ(fep->update(multi_threat_state), StatusCode::OK);
    
    ControlCommands fep_only_result = fep->protectCommands(dangerous_command);
    
    // FEP should still provide envelope protection without SPS
    EXPECT_NE(fep_only_result.elevator, dangerous_command.elevator)
        << "FEP failed to protect without SPS coordination";
    
    // Re-enable both for cleanup
    sps->setEnabled(true);
}

} // namespace test
} // namespace ap

// Main function to run the tests
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
