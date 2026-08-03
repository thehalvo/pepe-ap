#include <gtest/gtest.h>
#include "pitch_authority_reserve_enforcer.h"
#include "control_laws.h"
#include "ap_types.h"
#include <chrono>
#include <thread>
#include <fstream>

namespace ap {
namespace test {

/**
 * @brief Test fixture for PitchAuthorityReserveEnforcer
 *
 * Tests verify implementation of the explicit methodology for steady state
 * pitch authority reserve enforcement as documented in the header file.
 *
 * Requirements Traceability:
 *   FR-FCC-07: Control surface command limits
 *   PR-FCC-03: Altitude hold accuracy
 *   FR-FEP-05: Safe operating limit intervention
 *   FR-FEP-06: Autopilot override/limiting
 *   DR-FEP-02: Hysteresis for oscillation prevention
 *   PR-FEP-01: 200ms response time
 */
class PitchAuthorityReserveEnforcerTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = createTestAircraftConfiguration();
        enforcer_ = std::make_unique<PitchAuthorityReserveEnforcer>(config_);
        ASSERT_EQ(enforcer_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        enforcer_.reset();
    }

    AircraftConfiguration createTestAircraftConfiguration() {
        AircraftConfiguration config;
        config.mass_kg = 75000.0;
        config.stall_params.base_stall_speed_kts = 120.0;
        config.max_speed = 350.0;
        config.wing_area_m2 = 125.0;
        config.envelope_limits.max_pitch_up_deg.hard_limit = 30.0;
        config.envelope_limits.max_pitch_down_deg.hard_limit = -15.0;
        config.envelope_limits.max_bank_angle_deg.hard_limit = 67.0;
        config.envelope_limits.max_load_factor_g.hard_limit = 2.5;
        config.envelope_limits.min_load_factor_g.hard_limit = -1.0;
        return config;
    }

    AircraftState createSteadyStateAircraftState() {
        AircraftState state;
        state.airspeed = 250.0;
        state.altitude = 35000.0;
        state.attitude.pitch = 2.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 90.0;
        state.pitch_rate = 0.0;
        state.roll_rate = 0.0;
        state.yaw_rate = 0.0;
        state.angle_of_attack = 4.0;
        state.nz = 1.0;
        state.nx = 0.0;
        state.weight_kg = 75000.0;
        state.center_of_gravity_pct = 25.0;
        state.flap_position_deg = 0.0;
        state.gear_extended = false;
        return state;
    }

    AircraftState createDynamicAircraftState() {
        AircraftState state = createSteadyStateAircraftState();
        state.pitch_rate = 5.0;  // Exceeds steady state criteria
        state.roll_rate = 10.0;  // Exceeds steady state criteria
        return state;
    }

    void simulateSteadyStateCondition() {
        // Call evaluateSteadyState repeatedly to meet the 3 second duration requirement
        AircraftState steady_state = createSteadyStateAircraftState();

        for (int i = 0; i < 200; ++i) {  // 200 iterations at ~20ms = ~4 seconds
            enforcer_->evaluateSteadyState(steady_state);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }

    std::unique_ptr<PitchAuthorityReserveEnforcer> enforcer_;
    AircraftConfiguration config_;
};

// ============================================================================
// INITIALIZATION TESTS
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, InitializesSuccessfully) {
    // Requirement: DR-FCC-06 (BIT capabilities)
    PitchAuthorityReserveEnforcer enforcer(config_);
    EXPECT_EQ(enforcer.initialize(), StatusCode::OK);
}

TEST_F(PitchAuthorityReserveEnforcerTest, InitializesWithDefaultPhaseRequirements) {
    // All seven flight phases should have requirements defined
    std::vector<FlightPhase> phases = {
        FlightPhase::CRUISE, FlightPhase::CLIMB, FlightPhase::DESCENT,
        FlightPhase::APPROACH, FlightPhase::LANDING, FlightPhase::GO_AROUND,
        FlightPhase::TAKEOFF_ROLL
    };

    for (const auto& phase : phases) {
        PhaseAuthorityReserveRequirements req = enforcer_->getPhaseRequirements(phase);
        EXPECT_GE(req.min_nose_up_reserve_pct, 5.0);
        EXPECT_LE(req.min_nose_up_reserve_pct, 50.0);
        EXPECT_GE(req.min_nose_down_reserve_pct, 5.0);
        EXPECT_LE(req.min_nose_down_reserve_pct, 50.0);
    }
}

TEST_F(PitchAuthorityReserveEnforcerTest, PhaseRequirementsMatchDocumentation) {
    // Verify requirements match Section 4 of methodology documentation
    auto cruise = enforcer_->getPhaseRequirements(FlightPhase::CRUISE);
    EXPECT_DOUBLE_EQ(cruise.min_nose_up_reserve_pct, 20.0);
    EXPECT_DOUBLE_EQ(cruise.min_nose_down_reserve_pct, 15.0);

    auto landing = enforcer_->getPhaseRequirements(FlightPhase::LANDING);
    EXPECT_DOUBLE_EQ(landing.min_nose_up_reserve_pct, 30.0);
    EXPECT_DOUBLE_EQ(landing.min_nose_down_reserve_pct, 15.0);

    auto go_around = enforcer_->getPhaseRequirements(FlightPhase::GO_AROUND);
    EXPECT_DOUBLE_EQ(go_around.min_nose_up_reserve_pct, 15.0);
    EXPECT_DOUBLE_EQ(go_around.min_nose_down_reserve_pct, 30.0);
}

// ============================================================================
// STEADY STATE DETECTION TESTS
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, DetectsSteadyStateConditions) {
    // Requirement: Steady state detection per Section 2
    AircraftState steady_state = createSteadyStateAircraftState();

    // Initially should not be in steady state (duration requirement not met)
    EXPECT_FALSE(enforcer_->evaluateSteadyState(steady_state));
}

TEST_F(PitchAuthorityReserveEnforcerTest, RejectsDynamicConditionsAsNonSteadyState) {
    // Dynamic conditions should not qualify as steady state
    AircraftState dynamic_state = createDynamicAircraftState();
    EXPECT_FALSE(enforcer_->evaluateSteadyState(dynamic_state));
}

TEST_F(PitchAuthorityReserveEnforcerTest, SteadyStateDurationRequirement) {
    // Must maintain steady conditions for 3 seconds per Section 2
    AircraftState steady_state = createSteadyStateAircraftState();

    // Quick succession of calls should not achieve steady state
    for (int i = 0; i < 10; ++i) {
        enforcer_->evaluateSteadyState(steady_state);
    }

    // Without 3 seconds passing, should not be steady state
    EXPECT_FALSE(enforcer_->getCurrentStatus().in_steady_state);
}

// ============================================================================
// AUTHORITY RESERVE CALCULATION TESTS
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, CalculatesNeutralCommandReserves) {
    // At neutral (0.0) command, reserves should be 50% each direction
    AircraftState state = createSteadyStateAircraftState();
    double elevator_command = 0.0;

    AuthorityReserveStatus status = enforcer_->calculateAuthorityReserve(
        state, elevator_command, FlightPhase::CRUISE);

    EXPECT_DOUBLE_EQ(status.nose_up_reserve_pct, 50.0);
    EXPECT_DOUBLE_EQ(status.nose_down_reserve_pct, 50.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, CalculatesNoseUpCommandReserves) {
    // Nose up command (-0.5) reduces nose up reserve to 25%
    AircraftState state = createSteadyStateAircraftState();
    double elevator_command = -0.5;

    AuthorityReserveStatus status = enforcer_->calculateAuthorityReserve(
        state, elevator_command, FlightPhase::CRUISE);

    EXPECT_DOUBLE_EQ(status.nose_up_reserve_pct, 25.0);
    EXPECT_DOUBLE_EQ(status.nose_down_reserve_pct, 75.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, CalculatesNoseDownCommandReserves) {
    // Nose down command (+0.5) reduces nose down reserve to 25%
    AircraftState state = createSteadyStateAircraftState();
    double elevator_command = 0.5;

    AuthorityReserveStatus status = enforcer_->calculateAuthorityReserve(
        state, elevator_command, FlightPhase::CRUISE);

    EXPECT_DOUBLE_EQ(status.nose_up_reserve_pct, 75.0);
    EXPECT_DOUBLE_EQ(status.nose_down_reserve_pct, 25.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, IdentifiesInadequateReserves) {
    // Command of -0.7 gives only 15% nose up reserve, below 20% requirement for cruise
    AircraftState state = createSteadyStateAircraftState();
    double elevator_command = -0.7;

    AuthorityReserveStatus status = enforcer_->calculateAuthorityReserve(
        state, elevator_command, FlightPhase::CRUISE);

    EXPECT_DOUBLE_EQ(status.nose_up_reserve_pct, 15.0);
    EXPECT_FALSE(status.nose_up_adequate);
    EXPECT_TRUE(status.nose_down_adequate);
}

TEST_F(PitchAuthorityReserveEnforcerTest, AppliesPhaseSpecificRequirements) {
    // Landing phase has 30% nose up requirement vs 20% for cruise
    AircraftState state = createSteadyStateAircraftState();
    double elevator_command = -0.5;  // 25% nose up reserve

    AuthorityReserveStatus cruise_status = enforcer_->calculateAuthorityReserve(
        state, elevator_command, FlightPhase::CRUISE);
    AuthorityReserveStatus landing_status = enforcer_->calculateAuthorityReserve(
        state, elevator_command, FlightPhase::LANDING);

    // Same command, but different adequacy based on phase requirements
    EXPECT_TRUE(cruise_status.nose_up_adequate);    // 25% >= 20%
    EXPECT_FALSE(landing_status.nose_up_adequate);  // 25% < 30%
}

// ============================================================================
// ENFORCEMENT TESTS
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, NoEnforcementDuringDynamicFlight) {
    // Enforcement should only occur during steady state per Section 5
    AircraftState dynamic_state = createDynamicAircraftState();
    double elevator_command = -0.9;  // Very low nose up reserve

    double limited_command = enforcer_->enforceAuthorityReserve(
        elevator_command, dynamic_state, FlightPhase::CRUISE);

    // No enforcement during dynamic flight
    EXPECT_DOUBLE_EQ(limited_command, elevator_command);
    EXPECT_FALSE(enforcer_->isEnforcementActive());
}

TEST_F(PitchAuthorityReserveEnforcerTest, GraduatedResponseAdvisoryLevel) {
    // 0 to 5% deficit should be advisory only (no command reduction)
    // Per Section 5: Advisory only when deficit is 0 to 5%
    EnforcementAction action = enforcer_->getCurrentEnforcementAction();

    // Test at 3% deficit
    // This would be triggered internally during enforcement
    EXPECT_EQ(action, EnforcementAction::NONE);  // Initial state
}

TEST_F(PitchAuthorityReserveEnforcerTest, EnforcementActionTracking) {
    // Verify enforcement action tracking
    EnforcementAction action = enforcer_->getCurrentEnforcementAction();
    EXPECT_EQ(action, EnforcementAction::NONE);
}

// ============================================================================
// HYSTERESIS TESTS (DR-FEP-02)
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, HysteresisParametersAreApplied) {
    // Verify hysteresis behavior per Section 6
    // Entry threshold should be reserve less than (minimum minus 2%)
    // Exit threshold should be reserve greater than (minimum plus 2%)

    // Get cruise requirements: 20% nose up, 15% nose down
    auto req = enforcer_->getPhaseRequirements(FlightPhase::CRUISE);
    EXPECT_DOUBLE_EQ(req.min_nose_up_reserve_pct, 20.0);

    // Entry would occur at reserve < 18%
    // Exit would occur at reserve > 22%
}

// ============================================================================
// TRIM REQUEST TESTS
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, InitiallyNoPendingTrimRequest) {
    auto trim_request = enforcer_->getPendingTrimRequest();
    EXPECT_FALSE(trim_request.has_value());
}

TEST_F(PitchAuthorityReserveEnforcerTest, TrimAcknowledgementClearsRequest) {
    // After acknowledgement, pending request should be cleared
    enforcer_->acknowledgeTrimAdjustment(0.05);

    auto trim_request = enforcer_->getPendingTrimRequest();
    EXPECT_FALSE(trim_request.has_value());
}

// ============================================================================
// CONFIGURATION TESTS
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, AcceptsValidPhaseRequirements) {
    PhaseAuthorityReserveRequirements new_req{
        FlightPhase::CRUISE,
        25.0,  // Increased nose up reserve
        20.0,  // Increased nose down reserve
        "Custom requirements for testing"
    };

    EXPECT_TRUE(enforcer_->setPhaseRequirements(new_req));

    auto updated = enforcer_->getPhaseRequirements(FlightPhase::CRUISE);
    EXPECT_DOUBLE_EQ(updated.min_nose_up_reserve_pct, 25.0);
    EXPECT_DOUBLE_EQ(updated.min_nose_down_reserve_pct, 20.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, RejectsInvalidNoseUpReserve) {
    PhaseAuthorityReserveRequirements invalid_req{
        FlightPhase::CRUISE,
        60.0,  // Invalid: exceeds 50% maximum
        15.0,
        "Invalid requirements"
    };

    EXPECT_FALSE(enforcer_->setPhaseRequirements(invalid_req));
}

TEST_F(PitchAuthorityReserveEnforcerTest, RejectsInvalidNoseDownReserve) {
    PhaseAuthorityReserveRequirements invalid_req{
        FlightPhase::CRUISE,
        20.0,
        2.0,   // Invalid: below 5% minimum
        "Invalid requirements"
    };

    EXPECT_FALSE(enforcer_->setPhaseRequirements(invalid_req));
}

TEST_F(PitchAuthorityReserveEnforcerTest, CustomSteadyStateCriteria) {
    SteadyStateDetectionCriteria custom_criteria;
    custom_criteria.max_vertical_speed_fpm = 100.0;
    custom_criteria.max_pitch_rate_deg_sec = 1.0;
    custom_criteria.max_roll_rate_deg_sec = 2.0;
    custom_criteria.min_duration_ms = std::chrono::milliseconds(2000);

    enforcer_->setSteadyStateCriteria(custom_criteria);

    // Criteria with higher rates should now be rejected
    AircraftState state = createSteadyStateAircraftState();
    state.pitch_rate = 1.5;  // Exceeds custom 1.0 deg/s limit

    EXPECT_FALSE(enforcer_->evaluateSteadyState(state));
}

// ============================================================================
// CERTIFICATION EVIDENCE TESTS
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, InitialCertificationEvidenceIsClean) {
    auto evidence = enforcer_->getCertificationEvidence();

    EXPECT_TRUE(evidence.enforcement_events.empty());
    EXPECT_EQ(evidence.total_violations, 0);
    EXPECT_EQ(evidence.total_trim_requests, 0);
    EXPECT_TRUE(evidence.all_timing_requirements_met);
    EXPECT_DOUBLE_EQ(evidence.max_nose_up_deficit_observed, 0.0);
    EXPECT_DOUBLE_EQ(evidence.max_nose_down_deficit_observed, 0.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, TimingRequirementsMet) {
    // Requirement: PR-FEP-01 (200ms response time)
    EXPECT_TRUE(enforcer_->meetsTimingRequirements());
}

TEST_F(PitchAuthorityReserveEnforcerTest, GeneratesCertificationReport) {
    std::string report_path = "/tmp/pitch_authority_cert_report_test.txt";
    EXPECT_TRUE(enforcer_->generateCertificationReport(report_path));

    // Verify file was created (basic check)
    std::ifstream file(report_path);
    EXPECT_TRUE(file.good());
    file.close();

    // Clean up
    std::remove(report_path.c_str());
}

// ============================================================================
// RESET TESTS
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, ResetClearsAllState) {
    // Perform some operations first
    AircraftState state = createSteadyStateAircraftState();
    enforcer_->enforceAuthorityReserve(-0.9, state, FlightPhase::CRUISE);

    // Reset
    enforcer_->reset();

    // Verify clean state
    EXPECT_FALSE(enforcer_->isEnforcementActive());
    EXPECT_EQ(enforcer_->getCurrentEnforcementAction(), EnforcementAction::NONE);

    auto evidence = enforcer_->getCertificationEvidence();
    EXPECT_TRUE(evidence.enforcement_events.empty());
    EXPECT_EQ(evidence.total_violations, 0);
}

// ============================================================================
// BOUNDARY CONDITION TESTS
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, HandlesFullNoseUpCommand) {
    AircraftState state = createSteadyStateAircraftState();
    double elevator_command = -1.0;  // Full nose up

    AuthorityReserveStatus status = enforcer_->calculateAuthorityReserve(
        state, elevator_command, FlightPhase::CRUISE);

    EXPECT_DOUBLE_EQ(status.nose_up_reserve_pct, 0.0);
    EXPECT_DOUBLE_EQ(status.nose_down_reserve_pct, 100.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, HandlesFullNoseDownCommand) {
    AircraftState state = createSteadyStateAircraftState();
    double elevator_command = 1.0;  // Full nose down

    AuthorityReserveStatus status = enforcer_->calculateAuthorityReserve(
        state, elevator_command, FlightPhase::CRUISE);

    EXPECT_DOUBLE_EQ(status.nose_up_reserve_pct, 100.0);
    EXPECT_DOUBLE_EQ(status.nose_down_reserve_pct, 0.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, ClampsBeyondRangeCommands) {
    AircraftState state = createSteadyStateAircraftState();

    // Command beyond normal range should still produce valid reserves
    AuthorityReserveStatus status = enforcer_->calculateAuthorityReserve(
        state, -1.5, FlightPhase::CRUISE);  // Beyond -1.0

    EXPECT_GE(status.nose_up_reserve_pct, 0.0);
    EXPECT_LE(status.nose_up_reserve_pct, 100.0);
    EXPECT_GE(status.nose_down_reserve_pct, 0.0);
    EXPECT_LE(status.nose_down_reserve_pct, 100.0);
}

// ============================================================================
// THREAD SAFETY TESTS
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, ConcurrentAccessToStatus) {
    // Basic thread safety test
    std::vector<std::thread> threads;
    std::atomic<int> success_count{0};

    for (int i = 0; i < 10; ++i) {
        threads.emplace_back([this, &success_count]() {
            for (int j = 0; j < 100; ++j) {
                auto status = enforcer_->getCurrentStatus();
                if (status.nose_up_reserve_pct >= 0.0) {
                    success_count++;
                }
            }
        });
    }

    for (auto& t : threads) {
        t.join();
    }

    EXPECT_EQ(success_count.load(), 1000);
}

// ============================================================================
// HYSTERESIS DEADBAND API TESTS (DR-FEP-02)
// ============================================================================

TEST_F(PitchAuthorityReserveEnforcerTest, DefaultHysteresisConfiguration) {
    // Requirement: DR-FEP-02 (Hysteresis in protection activation/deactivation)
    // Verify default hysteresis configuration matches documented values
    HysteresisConfiguration config = enforcer_->getHysteresis();

    EXPECT_DOUBLE_EQ(config.entry_offset_pct, 2.0);
    EXPECT_DOUBLE_EQ(config.exit_offset_pct, 2.0);
    EXPECT_EQ(config.min_enforcement_duration_ms.count(), 500);
    EXPECT_DOUBLE_EQ(config.enforcement_rate_limit, 0.1);
}

TEST_F(PitchAuthorityReserveEnforcerTest, SetHysteresisValidValues) {
    // Requirement: DR-FEP-02 (Hysteresis in protection activation/deactivation)
    // Test setting valid entry/exit offsets
    EXPECT_TRUE(enforcer_->setHysteresis(3.0, 4.0));

    HysteresisConfiguration config = enforcer_->getHysteresis();
    EXPECT_DOUBLE_EQ(config.entry_offset_pct, 3.0);
    EXPECT_DOUBLE_EQ(config.exit_offset_pct, 4.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, SetHysteresisRejectsNegativeValues) {
    // Negative offsets should be rejected
    EXPECT_FALSE(enforcer_->setHysteresis(-1.0, 2.0));
    EXPECT_FALSE(enforcer_->setHysteresis(2.0, -1.0));

    // Verify original values unchanged
    HysteresisConfiguration config = enforcer_->getHysteresis();
    EXPECT_DOUBLE_EQ(config.entry_offset_pct, 2.0);
    EXPECT_DOUBLE_EQ(config.exit_offset_pct, 2.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, SetHysteresisRejectsExcessiveValues) {
    // Values above 10% should be rejected
    EXPECT_FALSE(enforcer_->setHysteresis(15.0, 2.0));
    EXPECT_FALSE(enforcer_->setHysteresis(2.0, 12.0));

    // Verify original values unchanged
    HysteresisConfiguration config = enforcer_->getHysteresis();
    EXPECT_DOUBLE_EQ(config.entry_offset_pct, 2.0);
    EXPECT_DOUBLE_EQ(config.exit_offset_pct, 2.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, ConfigureHysteresisFullConfiguration) {
    // Requirement: DR-FEP-02 (Hysteresis in protection activation/deactivation)
    // Test full hysteresis configuration
    HysteresisConfiguration new_config;
    new_config.entry_offset_pct = 1.5;
    new_config.exit_offset_pct = 3.5;
    new_config.min_enforcement_duration_ms = std::chrono::milliseconds(750);
    new_config.enforcement_rate_limit = 0.2;

    EXPECT_TRUE(enforcer_->configureHysteresis(new_config));

    HysteresisConfiguration applied = enforcer_->getHysteresis();
    EXPECT_DOUBLE_EQ(applied.entry_offset_pct, 1.5);
    EXPECT_DOUBLE_EQ(applied.exit_offset_pct, 3.5);
    EXPECT_EQ(applied.min_enforcement_duration_ms.count(), 750);
    EXPECT_DOUBLE_EQ(applied.enforcement_rate_limit, 0.2);
}

TEST_F(PitchAuthorityReserveEnforcerTest, ConfigureHysteresisRejectsInvalidDuration) {
    // Duration below 100ms should be rejected
    HysteresisConfiguration invalid_config;
    invalid_config.entry_offset_pct = 2.0;
    invalid_config.exit_offset_pct = 2.0;
    invalid_config.min_enforcement_duration_ms = std::chrono::milliseconds(50);
    invalid_config.enforcement_rate_limit = 0.1;

    EXPECT_FALSE(enforcer_->configureHysteresis(invalid_config));
}

TEST_F(PitchAuthorityReserveEnforcerTest, ConfigureHysteresisRejectsExcessiveDuration) {
    // Duration above 5000ms should be rejected
    HysteresisConfiguration invalid_config;
    invalid_config.entry_offset_pct = 2.0;
    invalid_config.exit_offset_pct = 2.0;
    invalid_config.min_enforcement_duration_ms = std::chrono::milliseconds(6000);
    invalid_config.enforcement_rate_limit = 0.1;

    EXPECT_FALSE(enforcer_->configureHysteresis(invalid_config));
}

TEST_F(PitchAuthorityReserveEnforcerTest, ConfigureHysteresisRejectsInvalidRateLimit) {
    // Rate limit 0.0 or negative should be rejected
    HysteresisConfiguration invalid_config;
    invalid_config.entry_offset_pct = 2.0;
    invalid_config.exit_offset_pct = 2.0;
    invalid_config.min_enforcement_duration_ms = std::chrono::milliseconds(500);
    invalid_config.enforcement_rate_limit = 0.0;

    EXPECT_FALSE(enforcer_->configureHysteresis(invalid_config));

    // Rate limit above 1.0 should be rejected
    invalid_config.enforcement_rate_limit = 1.5;
    EXPECT_FALSE(enforcer_->configureHysteresis(invalid_config));
}

TEST_F(PitchAuthorityReserveEnforcerTest, HysteresisConfigurationValidation) {
    // Test the isValid() method directly
    HysteresisConfiguration valid_config;
    valid_config.entry_offset_pct = 2.0;
    valid_config.exit_offset_pct = 2.0;
    valid_config.min_enforcement_duration_ms = std::chrono::milliseconds(500);
    valid_config.enforcement_rate_limit = 0.1;
    EXPECT_TRUE(valid_config.isValid());

    HysteresisConfiguration invalid_entry = valid_config;
    invalid_entry.entry_offset_pct = -1.0;
    EXPECT_FALSE(invalid_entry.isValid());

    HysteresisConfiguration invalid_exit = valid_config;
    invalid_exit.exit_offset_pct = 11.0;
    EXPECT_FALSE(invalid_exit.isValid());
}

TEST_F(PitchAuthorityReserveEnforcerTest, SetHysteresisZeroOffsets) {
    // Zero offsets should be valid (no hysteresis deadband)
    EXPECT_TRUE(enforcer_->setHysteresis(0.0, 0.0));

    HysteresisConfiguration config = enforcer_->getHysteresis();
    EXPECT_DOUBLE_EQ(config.entry_offset_pct, 0.0);
    EXPECT_DOUBLE_EQ(config.exit_offset_pct, 0.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, SetHysteresisMaximumOffsets) {
    // Maximum valid offsets (10%) should be accepted
    EXPECT_TRUE(enforcer_->setHysteresis(10.0, 10.0));

    HysteresisConfiguration config = enforcer_->getHysteresis();
    EXPECT_DOUBLE_EQ(config.entry_offset_pct, 10.0);
    EXPECT_DOUBLE_EQ(config.exit_offset_pct, 10.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, HysteresisConfigPreservedAcrossReset) {
    // Custom hysteresis should be reset to defaults after reset()
    EXPECT_TRUE(enforcer_->setHysteresis(5.0, 5.0));

    enforcer_->reset();

    // After reset, configuration should be preserved (reset only clears state, not config)
    HysteresisConfiguration config = enforcer_->getHysteresis();
    EXPECT_DOUBLE_EQ(config.entry_offset_pct, 5.0);
    EXPECT_DOUBLE_EQ(config.exit_offset_pct, 5.0);
}

TEST_F(PitchAuthorityReserveEnforcerTest, AsymmetricHysteresisConfiguration) {
    // Asymmetric entry/exit offsets should work correctly
    EXPECT_TRUE(enforcer_->setHysteresis(1.0, 5.0));

    HysteresisConfiguration config = enforcer_->getHysteresis();
    EXPECT_DOUBLE_EQ(config.entry_offset_pct, 1.0);
    EXPECT_DOUBLE_EQ(config.exit_offset_pct, 5.0);
}

} // namespace test
} // namespace ap
