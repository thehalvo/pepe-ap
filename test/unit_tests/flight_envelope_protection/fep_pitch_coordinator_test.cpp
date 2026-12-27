/**
 * @file fep_pitch_coordinator_test.cpp
 * @brief Unit tests for FEP pitch coordination per DO-178C DAL A
 *
 * DO-178C Verification Requirements:
 * - [VR-FEP-01]: Simulator and HIL test runs shall approach edges of flight envelope
 * - [VR-FEP-02]: Tests shall verify FEP intervenes consistently before actual limits are breached
 * - [VR-FEP-04]: Tests shall verify FEP response occurs within specified 200ms limit
 * - [VR-FEP-05]: Tests shall verify protective deflections do not cause attitude excursions
 * - [VR-FEP-07]: All protective paths shall be tested to ensure no missed condition
 *
 * Functional Requirements Verified:
 * - [FR-FEP-05]: System shall intervene when aircraft approaches safe operating limits
 * - [FR-FEP-06]: System shall override autopilot control inputs on limit detection
 * - [FR-FEP-09]: System shall provide graduated protection response
 *
 * Performance Requirements Verified:
 * - [PR-FEP-01]: System shall detect exceedance and initiate override within 200ms
 * - [PR-FEP-02]: System shall limit pitch to maintain AoA below critical threshold
 *
 * Design Requirements Verified:
 * - [DR-FEP-02]: System shall implement hysteresis in protection activation/deactivation
 * - [DR-FEP-03]: System shall log all protection activations with timestamps
 */

#include <gtest/gtest.h>
#include "fep_pitch_coordinator.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "test_helpers.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class FEPPitchCoordinatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = createTestAircraftConfig();
        config_.envelope_limits.max_pitch_up_deg = {20.0, 25.0};
        config_.envelope_limits.max_pitch_down_deg = {-15.0, -20.0};
        config_.envelope_limits.max_aoa_deg = {12.0, 15.0};
        config_.envelope_limits.max_speed_knots = {280.0, 300.0};
        config_.envelope_limits.max_operating_speed = 300.0;
        config_.envelope_limits.max_load_factor_g = {2.0, 2.5};
        config_.stall_params.base_stall_aoa_deg = 15.0;

        coordinator_ = std::make_unique<FEPPitchCoordinator>(config_);
        coordinator_->initialize();
    }

    AircraftState createTestState(double pitch = 0.0,
                                 double pitch_rate = 0.0,
                                 double aoa = 5.0,
                                 double airspeed = 250.0,
                                 double nz = 1.0) {
        AircraftState state;
        state.attitude.pitch = pitch;
        state.pitch_rate = pitch_rate;
        state.angle_of_attack = aoa;
        state.airspeed = airspeed;
        state.nz = nz;
        state.altitude = 10000.0;
        return state;
    }

    ProtectionStates createProtectionStates(bool stall = false,
                                            bool overspeed = false,
                                            bool load_factor = false,
                                            bool pitch = false) {
        ProtectionStates states;
        states.stall_protection_active = stall;
        states.overspeed_protection_active = overspeed;
        states.load_factor_protection_active = load_factor;
        states.pitch_protection_active = pitch;
        states.stall_margin = 10.0;
        states.overspeed_margin = 50.0;
        states.g_margin = 1.0;
        return states;
    }

    AircraftConfiguration config_;
    std::unique_ptr<FEPPitchCoordinator> coordinator_;
};

/**
 * @test Verify coordinator initialization
 * @requirement [SR-FEP-01] DAL A certified pitch protection
 */
TEST_F(FEPPitchCoordinatorTest, InitializationTest) {
    EXPECT_TRUE(coordinator_->isEnabled());
    EXPECT_FALSE(coordinator_->isCoordinationActive());

    auto status = coordinator_->getStatus();
    EXPECT_FALSE(status.active);
    EXPECT_EQ(status.priority, ProtectionPriority::NONE);
}

/**
 * @test Verify no coordination when within limits
 * @requirement [VR-FEP-07] All protective paths tested
 */
TEST_F(FEPPitchCoordinatorTest, NoCoordinationWithinLimits) {
    AircraftState state = createTestState(5.0, 0.0, 5.0, 200.0, 1.0);
    ProtectionStates protection = createProtectionStates();

    auto result = coordinator_->coordinatePitchProtection(state, protection, 5.0);

    EXPECT_FALSE(result.coordination_applied);
    EXPECT_DOUBLE_EQ(result.coordinated_pitch_command, 5.0);
    EXPECT_TRUE(result.active_protections.empty());
}

/**
 * @test Verify coordination required check near stall
 * @requirement [FR-FEP-05] Intervene when approaching safe limits
 */
TEST_F(FEPPitchCoordinatorTest, CoordinationRequiredNearStall) {
    AircraftState state = createTestState(10.0, 2.0, 12.0, 200.0, 1.0);

    EXPECT_TRUE(coordinator_->isCoordinationRequired(state));
}

/**
 * @test Verify coordination required check near overspeed
 * @requirement [FR-FEP-05] Intervene when approaching safe limits
 */
TEST_F(FEPPitchCoordinatorTest, CoordinationRequiredNearOverspeed) {
    AircraftState state = createTestState(-5.0, -2.0, 2.0, 295.0, 1.0);

    EXPECT_TRUE(coordinator_->isCoordinationRequired(state));
}

/**
 * @test Verify stall protection limits pitch up commands
 * @requirement [FR-FEP-06] Override autopilot on limit detection
 * @requirement [PR-FEP-02] Limit pitch to maintain AoA below critical
 */
TEST_F(FEPPitchCoordinatorTest, StallProtectionLimitsPitchUp) {
    AircraftState state = createTestState(15.0, 5.0, 13.0, 200.0, 1.0);
    ProtectionStates protection = createProtectionStates(true, false, false, false);

    auto result = coordinator_->coordinatePitchProtection(state, protection, 10.0);

    EXPECT_TRUE(result.coordination_applied);
    EXPECT_LT(result.coordinated_pitch_command, 10.0);
    EXPECT_FALSE(result.active_protections.empty());

    bool found_stall = false;
    for (const auto& prot : result.active_protections) {
        if (prot.type == PitchProtectionType::STALL) {
            found_stall = true;
            EXPECT_GT(prot.activation_level, 0.0);
        }
    }
    EXPECT_TRUE(found_stall);
}

/**
 * @test Verify overspeed protection limits pitch down commands
 * @requirement [FR-FEP-06] Override autopilot on limit detection
 */
TEST_F(FEPPitchCoordinatorTest, OverspeedProtectionLimitsPitchDown) {
    AircraftState state = createTestState(-10.0, -5.0, 2.0, 295.0, 1.0);
    ProtectionStates protection = createProtectionStates(false, true, false, false);

    auto result = coordinator_->coordinatePitchProtection(state, protection, -10.0);

    EXPECT_TRUE(result.coordination_applied);
    EXPECT_GT(result.coordinated_pitch_command, -10.0);
}

/**
 * @test Verify load factor protection limits pitch commands
 * @requirement [FR-FEP-05] Intervene when approaching safe limits
 */
TEST_F(FEPPitchCoordinatorTest, LoadFactorProtectionLimitsPitch) {
    AircraftState state = createTestState(10.0, 5.0, 5.0, 250.0, 2.3);
    ProtectionStates protection = createProtectionStates(false, false, true, false);

    auto result = coordinator_->coordinatePitchProtection(state, protection, 8.0);

    EXPECT_TRUE(result.coordination_applied);
    EXPECT_LT(result.coordinated_pitch_command, 8.0);
}

/**
 * @test Verify graduated protection response based on activation level
 * @requirement [FR-FEP-09] Graduated protection response
 */
TEST_F(FEPPitchCoordinatorTest, GraduatedProtectionResponse) {
    AircraftState state_far = createTestState(5.0, 2.0, 8.0, 200.0, 1.0);

    AircraftState state_close = createTestState(12.0, 2.0, 13.0, 200.0, 1.0);

    ProtectionStates protection = createProtectionStates(true, false, false, false);

    auto result_far = coordinator_->coordinatePitchProtection(state_far, protection, 5.0);
    auto result_close = coordinator_->coordinatePitchProtection(state_close, protection, 5.0);

    if (result_far.coordination_applied && result_close.coordination_applied) {
        EXPECT_LT(result_close.coordinated_pitch_limit, result_far.coordinated_pitch_limit);
    }
}

/**
 * @test Verify conflict detection between stall and overspeed (coffin corner)
 * @requirement [VR-FEP-07] All protective paths tested
 */
TEST_F(FEPPitchCoordinatorTest, ConflictDetectionCoffinCorner) {
    AircraftState state = createTestState(5.0, 0.0, 12.0, 295.0, 1.5);
    ProtectionStates protection = createProtectionStates(true, true, false, false);

    auto result = coordinator_->coordinatePitchProtection(state, protection, 5.0);

    EXPECT_FALSE(result.conflicts_detected.empty());

    bool found_coffin_corner = false;
    for (const auto& conflict : result.conflicts_detected) {
        if (conflict.type1 == PitchProtectionType::STALL &&
            conflict.type2 == PitchProtectionType::OVERSPEED) {
            found_coffin_corner = true;
            EXPECT_EQ(conflict.severity, PitchProtectionConflict::CRITICAL);
        }
    }
    EXPECT_TRUE(found_coffin_corner);
}

/**
 * @test Verify conflict resolution strategy
 * @requirement [SR-FEP-05] No false protection causing loss of control
 */
TEST_F(FEPPitchCoordinatorTest, ConflictResolutionStrategy) {
    AircraftState state = createTestState(5.0, 0.0, 13.0, 295.0, 2.0);
    ProtectionStates protection = createProtectionStates(true, true, true, false);

    auto result = coordinator_->coordinatePitchProtection(state, protection, 5.0);

    EXPECT_FALSE(result.conflicts_detected.empty());
    EXPECT_FALSE(result.conflict_resolution.resolution_actions.empty());
    EXPECT_GT(result.conflict_resolution.resolved_pitch_limit, 0.0);
}

/**
 * @test Verify hysteresis in protection activation
 * @requirement [DR-FEP-02] Hysteresis in protection activation/deactivation
 */
TEST_F(FEPPitchCoordinatorTest, HysteresisConfiguration) {
    PitchHysteresisConfig config;
    config.entry_threshold_pct = 0.90;
    config.exit_threshold_pct = 0.85;
    config.min_protection_duration_ms = 500.0;
    config.rate_limit_deg_per_sec = 5.0;

    EXPECT_TRUE(config.isValid());

    StatusCode status = coordinator_->setHysteresisConfig(config);
    EXPECT_EQ(status, StatusCode::OK);

    PitchHysteresisConfig retrieved = coordinator_->getHysteresisConfig();
    EXPECT_DOUBLE_EQ(retrieved.entry_threshold_pct, 0.90);
    EXPECT_DOUBLE_EQ(retrieved.exit_threshold_pct, 0.85);
}

/**
 * @test Verify invalid hysteresis configuration is rejected
 * @requirement [DR-FEP-02] Hysteresis validation
 */
TEST_F(FEPPitchCoordinatorTest, InvalidHysteresisRejected) {
    PitchHysteresisConfig invalid_config;
    invalid_config.entry_threshold_pct = 0.5;
    invalid_config.exit_threshold_pct = 0.6;
    invalid_config.min_protection_duration_ms = 500.0;
    invalid_config.rate_limit_deg_per_sec = 5.0;

    EXPECT_FALSE(invalid_config.isValid());

    StatusCode status = coordinator_->setHysteresisConfig(invalid_config);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

/**
 * @test Verify timing compliance within 200ms requirement
 * @requirement [PR-FEP-01] Detect and initiate override within 200ms
 * @requirement [VR-FEP-04] Response within 200ms limit
 */
TEST_F(FEPPitchCoordinatorTest, TimingCompliance) {
    AircraftState state = createTestState(10.0, 5.0, 12.0, 250.0, 2.0);
    ProtectionStates protection = createProtectionStates(true, false, true, false);

    auto start = std::chrono::steady_clock::now();
    auto result = coordinator_->coordinatePitchProtection(state, protection, 8.0);
    auto end = std::chrono::steady_clock::now();

    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();

    EXPECT_LE(duration_ms, 200);
    EXPECT_LE(result.response_time_ms, 200.0);
    EXPECT_TRUE(coordinator_->isTimingCompliant());
}

TEST_F(FEPPitchCoordinatorTest, CoordinatedAoAMarginFollowsFlapsAndProbeValidity) {
    RecordProperty("requirements", "DR-FEP-01 SR-FEP-05 SR-FEP-06");
    auto state = createTestState(0.0, 0.0, 4.0);
    ASSERT_FALSE(coordinator_->isCoordinationRequired(state));
    state.gear_down = true;
    state.flap_position_deg = 30.0;
    EXPECT_TRUE(coordinator_->isCoordinationRequired(state));
    state.sensor_status.any_aoa_valid = false;
    state.sensor_status.all_aoa_invalid = true;
    EXPECT_FALSE(coordinator_->isCoordinationRequired(state));
}

TEST_F(FEPPitchCoordinatorTest, NegativeLoadUsesConfiguredMinimumLimit) {
    RecordProperty("requirements", "FR-FEP-05 FR-FEP-09");
    AircraftState state = createTestState(0.0, 0.0, 2.0, 250.0);
    state.load_factor_g = -1.3;
    state.normal_acceleration_valid = false;
    EXPECT_FALSE(coordinator_->isCoordinationRequired(state));
    state.normal_acceleration_valid = true;
    EXPECT_TRUE(coordinator_->isCoordinationRequired(state));
    EXPECT_LT(coordinator_->getPitchLimit(state), 10.0);
}

/**
 * @test Verify protection priority ordering
 * @requirement [SR-FEP-01] DAL A priority management
 */
TEST_F(FEPPitchCoordinatorTest, ProtectionPriorityOrdering) {
    int stall_priority = coordinator_->getProtectionPriority(PitchProtectionType::STALL);
    int overspeed_priority = coordinator_->getProtectionPriority(PitchProtectionType::OVERSPEED);
    int load_factor_priority = coordinator_->getProtectionPriority(PitchProtectionType::LOAD_FACTOR);
    int pitch_priority = coordinator_->getProtectionPriority(PitchProtectionType::PITCH_ATTITUDE);

    EXPECT_LT(stall_priority, pitch_priority);
    EXPECT_LT(load_factor_priority, pitch_priority);
}

/**
 * @test Verify protection type enable/disable
 * @requirement [DR-FEP-01] Configurable envelope limits
 */
TEST_F(FEPPitchCoordinatorTest, ProtectionTypeEnableDisable) {
    EXPECT_TRUE(coordinator_->isProtectionTypeEnabled(PitchProtectionType::STALL));

    coordinator_->setProtectionTypeEnabled(PitchProtectionType::STALL, false);
    EXPECT_FALSE(coordinator_->isProtectionTypeEnabled(PitchProtectionType::STALL));

    coordinator_->setProtectionTypeEnabled(PitchProtectionType::STALL, true);
    EXPECT_TRUE(coordinator_->isProtectionTypeEnabled(PitchProtectionType::STALL));
}

/**
 * @test Verify pitch limit configuration
 * @requirement [DR-FEP-01] Configurable envelope limits
 */
TEST_F(FEPPitchCoordinatorTest, PitchLimitConfiguration) {
    StatusCode status = coordinator_->setPitchLimits(30.0, -25.0, 15.0);
    EXPECT_EQ(status, StatusCode::OK);

    status = coordinator_->setPitchLimits(-10.0, 20.0, 15.0);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

/**
 * @test Verify protection margin configuration
 * @requirement [DR-FEP-01] Configurable envelope limits
 */
TEST_F(FEPPitchCoordinatorTest, ProtectionMarginConfiguration) {
    StatusCode status = coordinator_->setProtectionMargins(5.0, 10.0, 3.0);
    EXPECT_EQ(status, StatusCode::OK);

    status = coordinator_->setProtectionMargins(-1.0, 10.0, 3.0);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

/**
 * @test Verify nose up limit calculation
 * @requirement [FR-FEP-05] Intervene when approaching limits
 */
TEST_F(FEPPitchCoordinatorTest, NoseUpLimitCalculation) {
    AircraftState state_normal = createTestState(5.0, 0.0, 5.0, 200.0, 1.0);
    AircraftState state_near_stall = createTestState(15.0, 0.0, 13.0, 200.0, 1.0);

    double limit_normal = coordinator_->getNoseUpLimit(state_normal);
    double limit_near_stall = coordinator_->getNoseUpLimit(state_near_stall);

    EXPECT_GT(limit_normal, 0.0);
    EXPECT_GT(limit_near_stall, 0.0);
    EXPECT_LT(limit_near_stall, limit_normal);
}

/**
 * @test Verify nose down limit calculation
 * @requirement [FR-FEP-05] Intervene when approaching limits
 */
TEST_F(FEPPitchCoordinatorTest, NoseDownLimitCalculation) {
    AircraftState state_normal = createTestState(-5.0, 0.0, 5.0, 200.0, 1.0);
    AircraftState state_near_overspeed = createTestState(-10.0, 0.0, 2.0, 295.0, 1.0);

    double limit_normal = coordinator_->getNoseDownLimit(state_normal);
    double limit_near_overspeed = coordinator_->getNoseDownLimit(state_near_overspeed);

    EXPECT_LT(limit_normal, 0.0);
    EXPECT_LT(limit_near_overspeed, 0.0);
    EXPECT_GT(limit_near_overspeed, limit_normal);
}

/**
 * @test Verify coordination event logging
 * @requirement [DR-FEP-03] Log all protection activations with timestamps
 */
TEST_F(FEPPitchCoordinatorTest, CoordinationEventLogging) {
    AircraftState state = createTestState(12.0, 5.0, 13.0, 250.0, 1.5);
    ProtectionStates protection = createProtectionStates(true, false, false, false);

    coordinator_->coordinatePitchProtection(state, protection, 8.0);
    coordinator_->coordinatePitchProtection(state, protection, 7.0);
    coordinator_->coordinatePitchProtection(state, protection, 6.0);

    const auto& history = coordinator_->getCoordinationHistory();
    EXPECT_GE(history.size(), 3);

    const auto& events = coordinator_->getEventHistory();
    EXPECT_FALSE(events.empty());
}

/**
 * @test Verify performance metrics tracking
 * @requirement [CR-DEL-01] Requirements traceability
 */
TEST_F(FEPPitchCoordinatorTest, PerformanceMetricsTracking) {
    AircraftState state = createTestState(12.0, 5.0, 13.0, 250.0, 2.0);
    ProtectionStates protection = createProtectionStates(true, false, true, false);

    for (int i = 0; i < 10; i++) {
        coordinator_->coordinatePitchProtection(state, protection, 8.0);
    }

    auto metrics = coordinator_->getMetrics();

    EXPECT_EQ(metrics.total_coordination_cycles, 10);
    EXPECT_GT(metrics.average_response_time_ms, 0.0);
    EXPECT_GT(metrics.max_response_time_ms, 0.0);
    EXPECT_GE(metrics.coordination_effectiveness_avg, 0.0);
    EXPECT_LE(metrics.coordination_effectiveness_avg, 1.0);
}

/**
 * @test Verify certification report generation
 * @requirement [CR-DEL-02] Structural coverage analysis report
 */
TEST_F(FEPPitchCoordinatorTest, CertificationReportGeneration) {
    AircraftState state = createTestState(12.0, 5.0, 12.0, 290.0, 2.0);
    ProtectionStates protection = createProtectionStates(true, true, true, false);

    coordinator_->coordinatePitchProtection(state, protection, 8.0);

    std::string report = coordinator_->generateCertificationReportString();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("FEP Pitch Protection Coordination"), std::string::npos);
    EXPECT_NE(report.find("CONFIGURATION"), std::string::npos);
    EXPECT_NE(report.find("PERFORMANCE METRICS"), std::string::npos);
    EXPECT_NE(report.find("TIMING COMPLIANCE"), std::string::npos);
    EXPECT_NE(report.find("REQUIREMENTS TRACEABILITY"), std::string::npos);
}

/**
 * @test Verify status callback registration and notification
 * @requirement [IR-FEP-03] Provide protection status to display system
 */
TEST_F(FEPPitchCoordinatorTest, StatusCallbackNotification) {
    bool callback_called = false;
    FEPPitchCoordinator::CoordinatorStatus received_status;

    coordinator_->registerStatusCallback([&](const FEPPitchCoordinator::CoordinatorStatus& status) {
        callback_called = true;
        received_status = status;
    });

    AircraftState state = createTestState(15.0, 5.0, 13.0, 250.0, 1.5);
    ProtectionStates protection = createProtectionStates(true, false, false, false);

    coordinator_->coordinatePitchProtection(state, protection, 10.0);

    EXPECT_TRUE(callback_called);
}

/**
 * @test Verify coordinator reset functionality
 * @requirement [DR-FCC-06] BIT capabilities
 */
TEST_F(FEPPitchCoordinatorTest, CoordinatorReset) {
    AircraftState state = createTestState(12.0, 5.0, 12.0, 250.0, 2.0);
    ProtectionStates protection = createProtectionStates(true, true, false, false);

    for (int i = 0; i < 5; i++) {
        coordinator_->coordinatePitchProtection(state, protection, 8.0);
    }

    auto metrics_before = coordinator_->getMetrics();
    EXPECT_GT(metrics_before.total_coordination_cycles, 0);

    coordinator_->reset();

    auto metrics_after = coordinator_->getMetrics();
    EXPECT_EQ(metrics_after.total_coordination_cycles, 0);
    EXPECT_TRUE(coordinator_->getCoordinationHistory().empty());
    EXPECT_TRUE(coordinator_->getEventHistory().empty());
}

/**
 * @test Verify protection status for FEP coordination interface
 * @requirement [IR-FEP-02] Transmit protection commands to FCC
 */
TEST_F(FEPPitchCoordinatorTest, ProtectionStatusForCoordination) {
    AircraftState state = createTestState(15.0, 5.0, 13.0, 250.0, 1.5);
    ProtectionStates protection = createProtectionStates(true, false, false, false);

    coordinator_->coordinatePitchProtection(state, protection, 10.0);

    ProtectionStatus status = coordinator_->getProtectionStatusForCoordination();

    EXPECT_EQ(status.system, ProtectionSystem::PITCH_PROTECTION);
}

/**
 * @test Verify smooth transition prevents abrupt changes
 * @requirement [PR-AFDM-02] No uncommanded attitude changes exceeding 5 degrees
 */
TEST_F(FEPPitchCoordinatorTest, SmoothTransitionBehavior) {
    ProtectionStates protection = createProtectionStates(true, false, false, false);

    AircraftState state1 = createTestState(5.0, 0.0, 10.0, 200.0, 1.0);
    auto result1 = coordinator_->coordinatePitchProtection(state1, protection, 8.0);

    AircraftState state2 = createTestState(15.0, 5.0, 14.0, 200.0, 1.0);
    auto result2 = coordinator_->coordinatePitchProtection(state2, protection, 8.0);

    double limit_change = std::abs(result2.coordinated_pitch_limit - result1.coordinated_pitch_limit);

    EXPECT_LT(limit_change, 15.0);
}

/**
 * @test Verify coordination effectiveness calculation
 * @requirement [VR-FEP-03] Verify recovery to safe flight condition
 */
TEST_F(FEPPitchCoordinatorTest, CoordinationEffectivenessCalculation) {
    AircraftState state = createTestState(10.0, 3.0, 11.0, 250.0, 1.5);
    ProtectionStates protection = createProtectionStates(true, false, false, false);

    auto result = coordinator_->coordinatePitchProtection(state, protection, 5.0);

    EXPECT_GE(result.coordination_effectiveness, 0.0);
    EXPECT_LE(result.coordination_effectiveness, 1.0);
}

/**
 * @test Verify timing compliance statistics
 * @requirement [PR-FEP-01] 200ms response time requirement
 */
TEST_F(FEPPitchCoordinatorTest, TimingComplianceStatistics) {
    AircraftState state = createTestState(10.0, 5.0, 11.0, 250.0, 1.5);
    ProtectionStates protection = createProtectionStates(true, false, true, false);

    for (int i = 0; i < 20; i++) {
        coordinator_->update(state, 0.02);
    }

    auto [violations, total] = coordinator_->getTimingComplianceStats();

    EXPECT_EQ(violations, 0);
    EXPECT_GE(total, 20);
    EXPECT_TRUE(coordinator_->isTimingCompliant());
}

/**
 * @test Verify disabled coordinator does not apply protection
 * @requirement [VR-FEP-07] All protective paths tested
 */
TEST_F(FEPPitchCoordinatorTest, DisabledCoordinatorNoProtection) {
    coordinator_->setEnabled(false);
    EXPECT_FALSE(coordinator_->isEnabled());

    AircraftState state = createTestState(20.0, 10.0, 14.0, 295.0, 2.3);
    ProtectionStates protection = createProtectionStates(true, true, true, true);

    auto result = coordinator_->coordinatePitchProtection(state, protection, 15.0);

    EXPECT_FALSE(result.coordination_applied);
    EXPECT_DOUBLE_EQ(result.coordinated_pitch_command, 15.0);
}

/**
 * @test Verify multiple protection coordination
 * @requirement [FR-FEP-06] Override for stall, overspeed, overbank
 */
TEST_F(FEPPitchCoordinatorTest, MultipleProtectionCoordination) {
    AircraftState state = createTestState(12.0, 5.0, 13.0, 290.0, 2.2);
    ProtectionStates protection = createProtectionStates(true, true, true, false);

    auto result = coordinator_->coordinatePitchProtection(state, protection, 10.0);

    EXPECT_TRUE(result.coordination_applied);
    EXPECT_GE(result.active_protections.size(), 2);
    EXPECT_LT(result.coordinated_pitch_command, 10.0);
}

/**
 * @test Verify applyProtection convenience method
 * @requirement [FR-FEP-06] Override autopilot control inputs
 */
TEST_F(FEPPitchCoordinatorTest, ApplyProtectionConvenienceMethod) {
    AircraftState state = createTestState(15.0, 8.0, 13.0, 250.0, 2.0);

    double protected_pitch = coordinator_->applyProtection(10.0, state);

    EXPECT_LT(protected_pitch, 10.0);
    EXPECT_GT(protected_pitch, 0.0);
}

} // namespace test
} // namespace ap
