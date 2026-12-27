/**
 * @file fep_load_factor_coordinator_test.cpp
 * @brief Unit tests for FEP load factor coordination per DO-178C DAL A
 *
 * DO-178C Verification Requirements:
 * - [VR-FEP-01]: Simulator and HIL test runs shall approach edges of flight envelope
 * - [VR-FEP-02]: Tests shall verify FEP intervenes consistently before actual limits are breached
 * - [VR-FEP-04]: Tests shall verify FEP response occurs within specified 200ms limit
 * - [VR-FEP-05]: Tests shall verify protective deflections do not cause structural overload
 * - [VR-FEP-07]: All protective paths shall be tested to ensure no missed condition
 *
 * Functional Requirements Verified:
 * - [FR-FEP-05]: System shall intervene when aircraft approaches safe operating limits
 * - [FR-FEP-06]: System shall override autopilot control inputs on limit detection
 * - [FR-FEP-09]: System shall provide graduated protection response
 *
 * Performance Requirements Verified:
 * - [PR-FEP-01]: System shall detect exceedance and initiate override within 200ms
 * - [PR-FEP-05]: Protection response shall not induce structural loads exceeding limit
 *
 * Design Requirements Verified:
 * - [DR-FEP-02]: System shall implement hysteresis in protection activation/deactivation
 * - [DR-FEP-03]: System shall log all protection activations with timestamps
 */

#include <gtest/gtest.h>
#include "fep_load_factor_coordinator.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include "test_helpers.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class FEPLoadFactorCoordinatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = createTestAircraftConfig();
        config_.envelope_limits.max_load_factor_g = {2.0, 2.5};   // soft, hard limits
        config_.envelope_limits.min_load_factor_g = {-0.5, -1.0}; // soft, hard limits

        coordinator_ = std::make_unique<FEPLoadFactorCoordinator>(config_);
        coordinator_->initialize();
    }

    AircraftState createTestState(double nz = 1.0,
                                 double airspeed = 250.0,
                                 double pitch = 0.0) {
        AircraftState state;
        state.nz = nz;
        state.airspeed = airspeed;
        state.attitude.pitch = pitch;
        state.altitude = 10000.0;
        state.vmo = 350.0;
        state.vstall_current = 120.0;
        return state;
    }

    AircraftConfiguration config_;
    std::unique_ptr<FEPLoadFactorCoordinator> coordinator_;
};

/**
 * @test Verify coordinator initialization
 * @requirement [SR-FEP-01] DAL A certified load factor protection
 */
TEST_F(FEPLoadFactorCoordinatorTest, InitializationTest) {
    EXPECT_TRUE(coordinator_->isEnabled());
    EXPECT_FALSE(coordinator_->isProtectionActive());

    auto status = coordinator_->getStatus();
    EXPECT_FALSE(status.active);
    EXPECT_EQ(status.intervention_type, LoadFactorInterventionType::NONE);
    EXPECT_EQ(status.priority, ProtectionPriority::NONE);
}

/**
 * @test Verify no intervention when within limits
 * @requirement [VR-FEP-07] All protective paths tested
 */
TEST_F(FEPLoadFactorCoordinatorTest, NoInterventionWithinLimits) {
    AircraftState state = createTestState(1.5);

    auto trigger = coordinator_->checkInterventionRequired(state);

    EXPECT_FALSE(trigger.positive_limit_exceeded);
    EXPECT_FALSE(trigger.negative_limit_exceeded);
    EXPECT_FALSE(trigger.positive_limit_approaching);
    EXPECT_FALSE(trigger.negative_limit_approaching);
    EXPECT_GT(trigger.margin_to_limit, 0.0);
}

TEST_F(FEPLoadFactorCoordinatorTest, OneGIsTheNominalTotalLoadFactor) {
    RecordProperty("requirements", "PR-FEP-05");
    const AircraftState state = createTestState(1.0);
    const auto trigger = coordinator_->checkInterventionRequired(state);

    EXPECT_DOUBLE_EQ(trigger.current_load_factor, 1.0);
    EXPECT_FALSE(trigger.positive_limit_approaching);
    EXPECT_FALSE(trigger.negative_limit_approaching);
    EXPECT_FALSE(coordinator_->isProtectionActive());
    EXPECT_DOUBLE_EQ(coordinator_->applyProtection(-5.0, state), -5.0);
}

TEST_F(FEPLoadFactorCoordinatorTest, StructuralBoundariesLimitCommandsAtAndBeyondBothSigns) {
    RecordProperty("requirements", "PR-FEP-05");
    const auto verify_boundary = [this](double load_factor, double commanded_pitch) {
        auto coordinator = std::make_unique<FEPLoadFactorCoordinator>(config_);
        ASSERT_EQ(coordinator->initialize(), StatusCode::OK);

        const AircraftState state = createTestState(load_factor);
        ASSERT_EQ(coordinator->update(state, 0.02), StatusCode::OK);
        ASSERT_TRUE(coordinator->isProtectionActive());

        EXPECT_DOUBLE_EQ(coordinator->applyProtection(commanded_pitch, state), 0.0);
    };

    verify_boundary(config_.envelope_limits.max_load_factor_g.hard_limit, -5.0);
    verify_boundary(config_.envelope_limits.max_load_factor_g.hard_limit + 0.5, -5.0);
    verify_boundary(config_.envelope_limits.min_load_factor_g.hard_limit, 5.0);
    verify_boundary(config_.envelope_limits.min_load_factor_g.hard_limit - 0.5, 5.0);
}

TEST_F(FEPLoadFactorCoordinatorTest, SignedLoadProtectionClearsOnLossAndResumesWithFreshData) {
    RecordProperty("requirements", "PR-FEP-05 SR-FEP-05 SR-FEP-06");
    auto state = createTestState();
    state.load_factor_g = -1.2;
    ASSERT_TRUE(coordinator_->checkInterventionRequired(state).negative_limit_exceeded);
    ASSERT_EQ(coordinator_->update(state, 0.02), StatusCode::OK);
    ASSERT_TRUE(coordinator_->isProtectionActive());
    EXPECT_DOUBLE_EQ(coordinator_->applyProtection(0.8, state), 0.0);
    EXPECT_DOUBLE_EQ(coordinator_->applyProtection(-0.8, state), -0.8);

    state.normal_acceleration_valid = false;
    EXPECT_FALSE(coordinator_->checkInterventionRequired(state).negative_limit_exceeded);
    EXPECT_DOUBLE_EQ(coordinator_->applyProtection(0.8, state), 0.8);
    ASSERT_EQ(coordinator_->update(state, 0.02), StatusCode::OK);
    EXPECT_FALSE(coordinator_->isProtectionActive());
    ASSERT_EQ(coordinator_->getLoadFactorHistory().size(), 1U);

    state.normal_acceleration_valid = true;
    state.nz = 2.6;
    ASSERT_EQ(coordinator_->update(state, 0.02), StatusCode::OK);
    EXPECT_TRUE(coordinator_->isProtectionActive());
    EXPECT_DOUBLE_EQ(coordinator_->applyProtection(-0.8, state), 0.0);
    EXPECT_DOUBLE_EQ(coordinator_->applyProtection(0.8, state), 0.8);
    EXPECT_DOUBLE_EQ(coordinator_->getLoadFactorHistory().back().rate_of_change, 0.0);
}

TEST_F(FEPLoadFactorCoordinatorTest, UnavailableLoadIsExcludedUntilAValidChannelReports) {
    RecordProperty("requirements", "PR-FEP-05 SR-FEP-04 SR-FEP-06");
    StandardFEP fep(config_);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);
    fep.setRedundantMonitoringEnabled(true);
    auto* coordinator = fep.getLoadFactorCoordinator();
    ASSERT_NE(coordinator, nullptr);

    AircraftState missing = createTestState();
    missing.normal_acceleration_valid = false;
    ASSERT_EQ(fep.updateRedundantMonitoring({missing, missing}), StatusCode::OK);
    ASSERT_EQ(fep.update(missing), StatusCode::OK);
    EXPECT_TRUE(coordinator->getLoadFactorHistory().empty());

    AircraftState measured = createTestState(3.0);
    ASSERT_EQ(fep.updateRedundantMonitoring({missing, measured}), StatusCode::OK);
    ASSERT_EQ(fep.update(missing), StatusCode::OK);
    ASSERT_EQ(coordinator->getLoadFactorHistory().size(), 1U);
    EXPECT_DOUBLE_EQ(coordinator->getLoadFactorHistory().back().load_factor, 3.0);
    EXPECT_TRUE(fep.getProtectionStatus(LimitType::MAX_LOAD_FACTOR).active);

    AircraftState published = createTestState(0.0);
    published.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    ASSERT_EQ(fep.update(published), StatusCode::OK);
    EXPECT_DOUBLE_EQ(coordinator->getLoadFactorHistory().back().load_factor, 0.0);
}

/**
 * @test Verify detection of positive g limit approach
 * @requirement [FR-FEP-05] Intervene when approaching safe limits
 * @requirement [VR-FEP-02] Intervenes before limits breached
 */
TEST_F(FEPLoadFactorCoordinatorTest, DetectPositiveGApproaching) {
    AircraftState state = createTestState(2.3);

    auto trigger = coordinator_->checkInterventionRequired(state);

    EXPECT_TRUE(trigger.positive_limit_approaching);
    EXPECT_FALSE(trigger.positive_limit_exceeded);
    EXPECT_EQ(trigger.positive_limit, 2.5);
}

/**
 * @test Verify detection of positive g limit exceeded
 * @requirement [FR-FEP-06] Override autopilot on limit detection
 */
TEST_F(FEPLoadFactorCoordinatorTest, DetectPositiveGExceeded) {
    AircraftState state = createTestState(2.7);

    auto trigger = coordinator_->checkInterventionRequired(state);

    EXPECT_TRUE(trigger.positive_limit_exceeded);
    EXPECT_TRUE(trigger.positive_limit_approaching);
    EXPECT_LT(trigger.margin_to_limit, 0.0);
}

/**
 * @test Verify detection of negative g limit approach
 * @requirement [FR-FEP-05] Intervene when approaching safe limits
 */
TEST_F(FEPLoadFactorCoordinatorTest, DetectNegativeGApproaching) {
    AircraftState state = createTestState(-0.8);

    auto trigger = coordinator_->checkInterventionRequired(state);

    EXPECT_TRUE(trigger.negative_limit_approaching);
    EXPECT_FALSE(trigger.negative_limit_exceeded);
}

/**
 * @test Verify detection of negative g limit exceeded
 * @requirement [FR-FEP-06] Override autopilot on limit detection
 */
TEST_F(FEPLoadFactorCoordinatorTest, DetectNegativeGExceeded) {
    AircraftState state = createTestState(-1.2);

    auto trigger = coordinator_->checkInterventionRequired(state);

    EXPECT_TRUE(trigger.negative_limit_exceeded);
    EXPECT_TRUE(trigger.negative_limit_approaching);
}

/**
 * @test Verify protection activation on positive g exceedance
 * @requirement [DR-FEP-03] Log all protection activations with timestamps
 */
TEST_F(FEPLoadFactorCoordinatorTest, ActivateProtectionPositiveG) {
    AircraftState state = createTestState(2.7);

    coordinator_->update(state, 0.02);

    EXPECT_TRUE(coordinator_->isProtectionActive());

    auto status = coordinator_->getStatus();
    EXPECT_TRUE(status.active);
    EXPECT_NE(status.intervention_type, LoadFactorInterventionType::NONE);
    EXPECT_EQ(status.priority, ProtectionPriority::HIGH);
    EXPECT_FALSE(status.protection_reason.empty());

    auto events = coordinator_->getEventHistory();
    EXPECT_FALSE(events.empty());
    EXPECT_TRUE(events.back().protection_active);
}

/**
 * @test Verify protection activation on negative g exceedance
 * @requirement [DR-FEP-03] Log all protection activations with timestamps
 */
TEST_F(FEPLoadFactorCoordinatorTest, ActivateProtectionNegativeG) {
    AircraftState state = createTestState(-1.2);

    coordinator_->update(state, 0.02);

    EXPECT_TRUE(coordinator_->isProtectionActive());

    auto metrics = coordinator_->getMetrics();
    EXPECT_EQ(metrics.negative_g_interventions, 1);
}

/**
 * @test Verify hysteresis prevents oscillation
 * @requirement [DR-FEP-02] Implement hysteresis in protection activation/deactivation
 */
TEST_F(FEPLoadFactorCoordinatorTest, HysteresisPreventsOscillation) {
    LoadFactorHysteresisConfig config;
    config.entry_threshold_pct = 0.90;
    config.exit_threshold_pct = 0.80;
    config.min_protection_duration_ms = 500.0;
    config.rate_limit_g_per_sec = 2.0;

    EXPECT_EQ(coordinator_->setHysteresisConfig(config), StatusCode::OK);

    AircraftState state_exceed = createTestState(2.7);
    coordinator_->update(state_exceed, 0.02);
    EXPECT_TRUE(coordinator_->isProtectionActive());

    AircraftState state_border = createTestState(2.4);
    for (int i = 0; i < 10; i++) {
        coordinator_->update(state_border, 0.02);
    }
    EXPECT_TRUE(coordinator_->isProtectionActive());

    AircraftState state_safe = createTestState(1.5);
    for (int i = 0; i < 50; i++) {
        coordinator_->update(state_safe, 0.02);
    }
    EXPECT_FALSE(coordinator_->isProtectionActive());
}

/**
 * @test Verify minimum protection duration
 * @requirement [DR-FEP-02] Hysteresis in protection activation/deactivation
 */
TEST_F(FEPLoadFactorCoordinatorTest, MinimumProtectionDuration) {
    AircraftState state_exceed = createTestState(2.7);
    coordinator_->update(state_exceed, 0.02);
    EXPECT_TRUE(coordinator_->isProtectionActive());

    AircraftState state_safe = createTestState(1.5);
    for (int i = 0; i < 5; i++) {
        coordinator_->update(state_safe, 0.02);
    }
    EXPECT_TRUE(coordinator_->isProtectionActive());
}

/**
 * @test Verify pitch command limiting
 * @requirement [PR-FEP-05] Protection shall not induce structural overload
 */
TEST_F(FEPLoadFactorCoordinatorTest, PitchCommandLimiting) {
    AircraftState state = createTestState(2.3);
    coordinator_->update(state, 0.02);

    double commanded_pitch = 10.0;
    double protected_pitch = coordinator_->applyProtection(commanded_pitch, state);

    EXPECT_LE(protected_pitch, commanded_pitch);
}

/**
 * @test Verify pitch limit calculation
 * @requirement [FR-FEP-09] Graduated protection response
 */
TEST_F(FEPLoadFactorCoordinatorTest, GraduatedPitchLimit) {
    AircraftState state_normal = createTestState(1.5);
    double limit_normal = coordinator_->getPitchLimit(state_normal);

    AircraftState state_approaching = createTestState(2.3);
    double limit_approaching = coordinator_->getPitchLimit(state_approaching);

    EXPECT_LT(limit_approaching, limit_normal);
}

/**
 * @test Verify timing compliance tracking
 * @requirement [PR-FEP-01] Detect exceedance and initiate override within 200ms
 * @requirement [VR-FEP-04] Verify FEP response within 200ms
 */
TEST_F(FEPLoadFactorCoordinatorTest, TimingComplianceTracking) {
    AircraftState state = createTestState(2.0);

    for (int i = 0; i < 100; i++) {
        coordinator_->update(state, 0.02);
    }

    auto [violations, total] = coordinator_->getTimingComplianceStats();
    EXPECT_EQ(violations, 0);
    EXPECT_EQ(total, 100);
    EXPECT_TRUE(coordinator_->isTimingCompliant());
}

/**
 * @test Verify load factor limits configuration
 */
TEST_F(FEPLoadFactorCoordinatorTest, ConfigureLoadFactorLimits) {
    EXPECT_EQ(coordinator_->setLoadFactorLimits(3.0, -1.5), StatusCode::OK);

    AircraftState state = createTestState(2.7);
    auto trigger = coordinator_->checkInterventionRequired(state);

    EXPECT_FALSE(trigger.positive_limit_exceeded);
    EXPECT_EQ(trigger.positive_limit, 3.0);
}

/**
 * @test Verify invalid limits rejected
 */
TEST_F(FEPLoadFactorCoordinatorTest, InvalidLimitsRejected) {
    EXPECT_EQ(coordinator_->setLoadFactorLimits(-1.0, 0.5), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(coordinator_->setLoadFactorLimits(15.0, -1.0), StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @test Verify protection margins configuration
 */
TEST_F(FEPLoadFactorCoordinatorTest, ConfigureProtectionMargins) {
    EXPECT_EQ(coordinator_->setProtectionMargins(0.5, 0.5), StatusCode::OK);

    auto config = coordinator_->getHysteresisConfig();
    EXPECT_TRUE(config.isValid());
}

/**
 * @test Verify invalid margins rejected
 */
TEST_F(FEPLoadFactorCoordinatorTest, InvalidMarginsRejected) {
    EXPECT_EQ(coordinator_->setProtectionMargins(-0.1, 0.3), StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @test Verify hysteresis configuration
 * @requirement [DR-FEP-02] Configurable hysteresis
 */
TEST_F(FEPLoadFactorCoordinatorTest, ConfigureHysteresis) {
    LoadFactorHysteresisConfig config;
    config.entry_threshold_pct = 0.85;
    config.exit_threshold_pct = 0.75;
    config.min_protection_duration_ms = 300.0;
    config.rate_limit_g_per_sec = 3.0;

    EXPECT_EQ(coordinator_->setHysteresisConfig(config), StatusCode::OK);

    auto retrieved = coordinator_->getHysteresisConfig();
    EXPECT_DOUBLE_EQ(retrieved.entry_threshold_pct, 0.85);
    EXPECT_DOUBLE_EQ(retrieved.exit_threshold_pct, 0.75);
}

/**
 * @test Verify invalid hysteresis rejected
 */
TEST_F(FEPLoadFactorCoordinatorTest, InvalidHysteresisRejected) {
    LoadFactorHysteresisConfig invalid_config;
    invalid_config.entry_threshold_pct = 0.5;
    invalid_config.exit_threshold_pct = 0.7;
    invalid_config.min_protection_duration_ms = 100.0;
    invalid_config.rate_limit_g_per_sec = 1.0;

    EXPECT_EQ(coordinator_->setHysteresisConfig(invalid_config), StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @test Verify performance metrics tracking
 */
TEST_F(FEPLoadFactorCoordinatorTest, PerformanceMetricsTracking) {
    AircraftState state_exceed = createTestState(2.7);
    coordinator_->update(state_exceed, 0.02);

    AircraftState state_safe = createTestState(1.5);
    for (int i = 0; i < 50; i++) {
        coordinator_->update(state_safe, 0.02);
    }

    auto metrics = coordinator_->getMetrics();
    EXPECT_GE(metrics.total_activations, 1);
    EXPECT_GE(metrics.positive_g_interventions, 1);
    EXPECT_GT(metrics.max_positive_g_recorded, 2.5);
}

/**
 * @test Verify load factor history tracking
 */
TEST_F(FEPLoadFactorCoordinatorTest, LoadFactorHistoryTracking) {
    AircraftState state = createTestState(1.5);

    for (int i = 0; i < 10; i++) {
        state.nz = 1.0 + 0.1 * i;
        coordinator_->update(state, 0.02);
    }

    const auto& history = coordinator_->getLoadFactorHistory();
    EXPECT_EQ(history.size(), 10);

    for (size_t i = 0; i < history.size(); i++) {
        EXPECT_NEAR(history[i].load_factor, 1.0 + 0.1 * i, 0.001);
    }
}

/**
 * @test Verify coordination status for FEP integration
 */
TEST_F(FEPLoadFactorCoordinatorTest, ProtectionStatusForCoordination) {
    AircraftState state = createTestState(2.7);
    coordinator_->update(state, 0.02);

    auto status = coordinator_->getProtectionStatusForCoordination();
    EXPECT_EQ(status.system, ProtectionSystem::LOAD_FACTOR_PROTECTION);
    EXPECT_TRUE(status.active);
    EXPECT_EQ(status.priority, ProtectionPriority::HIGH);
    EXPECT_FALSE(status.reason.empty());
}

/**
 * @test Verify status callback notification
 */
TEST_F(FEPLoadFactorCoordinatorTest, StatusCallbackNotification) {
    bool callback_called = false;
    FEPLoadFactorCoordinator::CoordinatorStatus received_status;

    coordinator_->registerStatusCallback([&](const FEPLoadFactorCoordinator::CoordinatorStatus& status) {
        callback_called = true;
        received_status = status;
    });

    AircraftState state = createTestState(2.7);
    coordinator_->update(state, 0.02);

    EXPECT_TRUE(callback_called);
    EXPECT_TRUE(received_status.active);
}

/**
 * @test Verify certification report generation
 * @requirement [DR-FEP-03] Certification evidence generation
 */
TEST_F(FEPLoadFactorCoordinatorTest, CertificationReportGeneration) {
    AircraftState state = createTestState(2.7);
    coordinator_->update(state, 0.02);

    std::string report = coordinator_->generateCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("Load Factor Coordinator"), std::string::npos);
    EXPECT_NE(report.find("DAL"), std::string::npos);
    EXPECT_NE(report.find("FR-FEP-05"), std::string::npos);
    EXPECT_NE(report.find("DR-FEP-02"), std::string::npos);
}

/**
 * @test Verify enable/disable functionality
 */
TEST_F(FEPLoadFactorCoordinatorTest, EnableDisableFunctionality) {
    EXPECT_TRUE(coordinator_->isEnabled());

    coordinator_->setEnabled(false);
    EXPECT_FALSE(coordinator_->isEnabled());

    AircraftState state = createTestState(2.7);
    coordinator_->update(state, 0.02);
    EXPECT_FALSE(coordinator_->isProtectionActive());

    coordinator_->setEnabled(true);
    EXPECT_TRUE(coordinator_->isEnabled());
}

/**
 * @test Verify disabling during active protection
 */
TEST_F(FEPLoadFactorCoordinatorTest, DisableDuringActiveProtection) {
    AircraftState state = createTestState(2.7);
    coordinator_->update(state, 0.02);
    EXPECT_TRUE(coordinator_->isProtectionActive());

    coordinator_->setEnabled(false);
    EXPECT_FALSE(coordinator_->isProtectionActive());
}

/**
 * @test Verify rate of change calculation
 */
TEST_F(FEPLoadFactorCoordinatorTest, RateOfChangeCalculation) {
    AircraftState state1 = createTestState(1.0);
    coordinator_->update(state1, 0.02);

    AircraftState state2 = createTestState(1.5);
    coordinator_->update(state2, 0.02);

    auto trigger = coordinator_->checkInterventionRequired(state2);
    EXPECT_GT(trigger.rate_of_change, 0.0);
}

/**
 * @test Verify intervention type determination
 */
TEST_F(FEPLoadFactorCoordinatorTest, InterventionTypeDetermination) {
    AircraftState state_mild = createTestState(2.6);
    coordinator_->update(state_mild, 0.02);
    auto status_mild = coordinator_->getStatus();

    coordinator_->deactivateProtection();

    AircraftState state_severe = createTestState(3.2);
    coordinator_->update(state_severe, 0.02);
    auto status_severe = coordinator_->getStatus();

    EXPECT_NE(status_mild.intervention_type, LoadFactorInterventionType::NONE);
    EXPECT_NE(status_severe.intervention_type, LoadFactorInterventionType::NONE);
}

/**
 * @test Verify MCDC coverage for positive limit path
 * @requirement [SR-FEP-02] Full DO-178C MC/DC coverage
 */
TEST_F(FEPLoadFactorCoordinatorTest, MCDCPositiveLimitPath) {
    AircraftState state_below = createTestState(2.0);
    auto trigger_below = coordinator_->checkInterventionRequired(state_below);
    EXPECT_FALSE(trigger_below.positive_limit_exceeded);

    AircraftState state_above = createTestState(2.7);
    auto trigger_above = coordinator_->checkInterventionRequired(state_above);
    EXPECT_TRUE(trigger_above.positive_limit_exceeded);

    AircraftState state_at = createTestState(2.5);
    auto trigger_at = coordinator_->checkInterventionRequired(state_at);
    EXPECT_FALSE(trigger_at.positive_limit_exceeded);
}

/**
 * @test Verify MCDC coverage for negative limit path
 * @requirement [SR-FEP-02] Full DO-178C MC/DC coverage
 */
TEST_F(FEPLoadFactorCoordinatorTest, MCDCNegativeLimitPath) {
    AircraftState state_above = createTestState(0.0);
    auto trigger_above = coordinator_->checkInterventionRequired(state_above);
    EXPECT_FALSE(trigger_above.negative_limit_exceeded);

    AircraftState state_below = createTestState(-1.2);
    auto trigger_below = coordinator_->checkInterventionRequired(state_below);
    EXPECT_TRUE(trigger_below.negative_limit_exceeded);

    AircraftState state_at = createTestState(-1.0);
    auto trigger_at = coordinator_->checkInterventionRequired(state_at);
    EXPECT_FALSE(trigger_at.negative_limit_exceeded);
}

/**
 * @test Boundary test at exact limit values
 * @requirement [VR-FEP-01] Test at edges of flight envelope
 */
TEST_F(FEPLoadFactorCoordinatorTest, BoundaryAtExactLimits) {
    AircraftState state_pos_limit = createTestState(2.5);
    auto trigger_pos = coordinator_->checkInterventionRequired(state_pos_limit);
    EXPECT_FALSE(trigger_pos.positive_limit_exceeded);
    EXPECT_TRUE(trigger_pos.positive_limit_approaching);

    AircraftState state_neg_limit = createTestState(-1.0);
    auto trigger_neg = coordinator_->checkInterventionRequired(state_neg_limit);
    EXPECT_FALSE(trigger_neg.negative_limit_exceeded);
    EXPECT_TRUE(trigger_neg.negative_limit_approaching);
}

} // namespace test
} // namespace ap
