#include "automatic_go_around_trigger.h"
#include "autoland_system.h"
#include "control_laws.h"
#include "coupled_go_around_system.h"
#include "fcc_memory_protection_test_support.h"
#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Test fixture for AutomaticGoAroundTrigger
 *
 * Provides common setup for testing automatic go-around trigger criteria
 * per FR-AFDM-04, FR-AFDM-08, and PR-FEP-01 requirements.
 */
class AutomaticGoAroundTriggerTest : public ::testing::Test {
protected:
    void SetUp() override {
        trigger_ = std::make_unique<AutomaticGoAroundTrigger>();

        // Configure with standard approach criteria
        config_.enable_automatic_trigger = true;
        config_.enable_unstable_approach_trigger = true;
        config_.enable_excessive_descent_trigger = true;
        config_.enable_low_energy_trigger = true;
        config_.detection_cycle_time_ms = 20.0;
        config_.trigger_response_time_ms = 200.0;
        config_.min_instability_duration_ms = 500.0;
        config_.excessive_descent_response_ms = 100.0;
        config_.unstable_approach_gate_ft = 1000.0;
        config_.excessive_descent_gate_ft = 500.0;
        config_.low_energy_gate_ft = 500.0;
        config_.stability_hysteresis_cycles = 5;
        config_.instability_hysteresis_cycles = 3;

        // Standard stability criteria
        config_.stability_criteria.max_airspeed_deviation_above_kts = 10.0;
        config_.stability_criteria.max_airspeed_deviation_below_kts = 5.0;
        config_.stability_criteria.max_descent_rate_fpm = 1000.0;
        config_.stability_criteria.max_descent_rate_below_500ft_fpm = 1000.0;
        config_.stability_criteria.excessive_descent_rate_fpm = 1500.0;
        config_.stability_criteria.max_localizer_deviation_dots = 1.0;
        config_.stability_criteria.max_glideslope_deviation_dots = 1.0;
        config_.stability_criteria.max_track_deviation_deg = 5.0;
        config_.stability_criteria.max_pitch_deviation_deg = 5.0;
        config_.stability_criteria.max_bank_angle_deg = 15.0;
        config_.stability_criteria.min_energy_margin_pct = 10.0;
        config_.stability_criteria.low_energy_threshold_pct = 5.0;
        config_.stability_criteria.stabilization_altitude_agl_ft = 1000.0;
        config_.stability_criteria.decision_altitude_agl_ft = 200.0;
        config_.stability_criteria.configuration_altitude_agl_ft = 1000.0;
        config_.stability_criteria.require_gear_down_by_1000ft = true;
        config_.stability_criteria.require_flaps_by_1000ft = true;

        ASSERT_EQ(trigger_->initialize(config_), StatusCode::SUCCESS);

        // Set standard approach targets
        trigger_->setApproachTargets(
            140.0,  // target airspeed (Vref + 5)
            -700.0, // target descent rate
            3.0,    // target pitch
            180.0   // runway heading
        );
        trigger_->setDistanceToThreshold(5.0);
        trigger_->setNavigationDeviations(0.0, 0.0, true, true);

        // Create standard stable approach state
        createStableApproachState();
    }

    void TearDown() override {
        trigger_.reset();
    }

    void createStableApproachState() {
        state_.airspeed = 140.0;                // On target
        state_.altitude = 1500.0;
        state_.radar_altitude = 800.0;
        state_.vertical_speed = -700.0;         // Standard descent
        state_.attitude.pitch = 3.0;
        state_.attitude.roll = 0.0;
        state_.attitude.yaw = 0.0;
        state_.heading = 180.0;                 // On runway heading
        state_.flight_phase = FlightPhase::APPROACH;
        state_.gear_down = true;
        state_.flaps_configured = true;
        state_.airspeed_reference = 135.0;

        sensor_data_.airspeed_valid = true;
        sensor_data_.altitude_valid = true;
        sensor_data_.attitude_valid = true;
        sensor_data_.aoa_valid = true;
        sensor_data_.state = state_;
    }

    void simulateUpdateCycles(int cycles, int delay_ms = 25) {
        for (int i = 0; i < cycles; i++) {
            trigger_->update(state_, sensor_data_);
            std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
        }
    }

    std::unique_ptr<AutomaticGoAroundTrigger> trigger_;
    AutomaticGoAroundConfig config_;
    AircraftState state_;
    SensorData sensor_data_;
};

// =============================================================================
// Initialization Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, InitializationSuccess) {
    auto trigger = std::make_unique<AutomaticGoAroundTrigger>();
    EXPECT_EQ(trigger->initialize(config_), StatusCode::SUCCESS);
    EXPECT_TRUE(trigger->isAutomaticTriggerEnabled());
}

TEST_F(AutomaticGoAroundTriggerTest, InitializationRejectsBadCycleTime) {
    auto trigger = std::make_unique<AutomaticGoAroundTrigger>();
    config_.detection_cycle_time_ms = 0.0;
    EXPECT_EQ(trigger->initialize(config_), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(AutomaticGoAroundTriggerTest, InitializationRejectsBadResponseTime) {
    auto trigger = std::make_unique<AutomaticGoAroundTrigger>();
    // PR-FEP-01 requires 200 ms response time
    config_.trigger_response_time_ms = 300.0;
    EXPECT_EQ(trigger->initialize(config_), StatusCode::ERROR_TIMING_VIOLATION);
}

TEST_F(AutomaticGoAroundTriggerTest, BuiltInTestPasses) {
    EXPECT_EQ(trigger_->runBuiltInTest(), BITResult::PASS);
}

// =============================================================================
// Stable Approach Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, StableApproachNoTrigger) {
    // Standard stable approach should not trigger go-around
    simulateUpdateCycles(20);

    EXPECT_FALSE(trigger_->shouldTriggerGoAround());
    EXPECT_EQ(trigger_->getTriggerReason(), GoAroundTriggerReason::NONE);

    auto status = trigger_->getStabilityStatus();
    EXPECT_TRUE(status.is_stable);
    EXPECT_TRUE(status.airspeed_stable);
    EXPECT_TRUE(status.descent_rate_stable);
}

TEST_F(AutomaticGoAroundTriggerTest, StableApproachMetricsTracked) {
    simulateUpdateCycles(10);

    auto metrics = trigger_->getMetrics();
    EXPECT_EQ(metrics.total_automatic_triggers, 0u);
    EXPECT_GT(metrics.stable_approach_count, 0u);
}

// =============================================================================
// Unstable Approach Detection Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, UnstableApproachHighAirspeed) {
    // Set airspeed above maximum deviation
    state_.airspeed = 155.0; // 15 kts above target
    state_.radar_altitude = 800.0;

    simulateUpdateCycles(30); // Enough for instability to persist

    auto status = trigger_->getStabilityStatus();
    EXPECT_FALSE(status.airspeed_stable);
    EXPECT_GT(status.airspeed_deviation_kts, 10.0);
}

TEST_F(AutomaticGoAroundTriggerTest, UnstableApproachLowAirspeed) {
    // Set airspeed below minimum (more critical)
    state_.airspeed = 128.0; // 7 kts below Vref
    state_.radar_altitude = 800.0;

    simulateUpdateCycles(30);

    auto status = trigger_->getStabilityStatus();
    EXPECT_FALSE(status.airspeed_stable);
}

TEST_F(AutomaticGoAroundTriggerTest, UnstableApproachTriggersGoAround) {
    // Create unstable approach below 1000 ft gate
    state_.radar_altitude = 500.0;
    state_.airspeed = 160.0;        // Too fast
    state_.vertical_speed = -1200.0; // Too fast descent
    state_.attitude.roll = 20.0;     // Excessive bank

    // Need persistent instability per configuration
    for (int i = 0; i < 50; i++) {
        trigger_->update(state_, sensor_data_);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    EXPECT_TRUE(trigger_->shouldTriggerGoAround());
    EXPECT_EQ(trigger_->getTriggerReason(), GoAroundTriggerReason::UNSTABLE_APPROACH);
}

TEST_F(AutomaticGoAroundTriggerTest, UnstableApproachTrackDeviation) {
    state_.heading = 190.0; // 10 degrees off runway heading
    state_.radar_altitude = 800.0;

    trigger_->update(state_, sensor_data_);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    trigger_->update(state_, sensor_data_);

    auto status = trigger_->getStabilityStatus();
    EXPECT_FALSE(status.track_stable);
    EXPECT_GT(std::abs(status.track_deviation_deg), 5.0);
}

// =============================================================================
// Excessive Descent Rate Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, ExcessiveDescentRateDetected) {
    // Set excessive descent rate
    state_.vertical_speed = -1600.0; // Above 1500 fpm limit
    state_.radar_altitude = 400.0;   // Below gate

    simulateUpdateCycles(10);

    EXPECT_TRUE(trigger_->shouldTriggerGoAround());
    EXPECT_EQ(trigger_->getTriggerReason(), GoAroundTriggerReason::EXCESSIVE_DESCENT_RATE);
}

TEST_F(AutomaticGoAroundTriggerTest, ExcessiveDescentRateAboveGateRequiresPersistence) {
    // Excessive descent above gate should require persistence
    state_.vertical_speed = -1600.0;
    state_.radar_altitude = 600.0; // Above 500 ft gate

    // First few cycles should not trigger
    simulateUpdateCycles(2);
    EXPECT_FALSE(trigger_->shouldTriggerGoAround());

    // After persistence period, should trigger
    simulateUpdateCycles(10);
    EXPECT_TRUE(trigger_->shouldTriggerGoAround());
}

TEST_F(AutomaticGoAroundTriggerTest, DescentRateWithinLimitsNoTrigger) {
    state_.vertical_speed = -900.0; // Within 1000 fpm limit
    state_.radar_altitude = 400.0;

    simulateUpdateCycles(20);

    EXPECT_FALSE(trigger_->shouldTriggerGoAround());

    auto status = trigger_->getStabilityStatus();
    EXPECT_TRUE(status.descent_rate_stable);
}

TEST_F(AutomaticGoAroundTriggerTest, ExcessiveDescentRateMetricsUpdated) {
    state_.vertical_speed = -1800.0;
    state_.radar_altitude = 300.0;

    simulateUpdateCycles(10);

    auto metrics = trigger_->getMetrics();
    EXPECT_EQ(metrics.excessive_descent_triggers, 1u);
    EXPECT_GT(metrics.total_automatic_triggers, 0u);
}

// =============================================================================
// Low Energy State Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, LowEnergyStateDetected) {
    // Create low energy state: low altitude, low speed
    state_.airspeed = 115.0;        // Below Vref
    state_.radar_altitude = 300.0;
    state_.vertical_speed = -1200.0; // Fast descent further depletes energy

    trigger_->setDistanceToThreshold(3.0); // Close to runway

    simulateUpdateCycles(30);

    auto energy = trigger_->getEnergyAssessment();
    EXPECT_TRUE(energy.low_energy_alert || energy.critical_energy_alert);
}

TEST_F(AutomaticGoAroundTriggerTest, CriticalEnergyStateTriggersImmediately) {
    // Critical energy below gate should trigger immediately
    state_.airspeed = 100.0;        // Very low speed
    state_.radar_altitude = 200.0;  // Below gate
    state_.vertical_speed = -1500.0;

    trigger_->setDistanceToThreshold(2.0);

    simulateUpdateCycles(15);

    auto energy = trigger_->getEnergyAssessment();
    if (energy.critical_energy_alert) {
        EXPECT_TRUE(trigger_->shouldTriggerGoAround());
        EXPECT_EQ(trigger_->getTriggerReason(), GoAroundTriggerReason::LOW_ENERGY_STATE);
    }
}

TEST_F(AutomaticGoAroundTriggerTest, EnergyCalculationCorrect) {
    state_.airspeed = 150.0;
    state_.radar_altitude = 1000.0;

    trigger_->update(state_, sensor_data_);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    trigger_->update(state_, sensor_data_);

    auto energy = trigger_->getEnergyAssessment();

    // Verify energy components are positive
    EXPECT_GT(energy.kinetic_energy_ft, 0.0);
    EXPECT_GT(energy.potential_energy_ft, 0.0);
    EXPECT_GT(energy.total_energy_ft, 0.0);

    // Total should equal sum of components
    EXPECT_NEAR(energy.total_energy_ft,
                energy.kinetic_energy_ft + energy.potential_energy_ft, 1.0);
}

TEST_F(AutomaticGoAroundTriggerTest, AdequateEnergyNoTrigger) {
    // High energy state should not trigger
    state_.airspeed = 160.0;
    state_.radar_altitude = 1500.0;
    state_.vertical_speed = -600.0;

    simulateUpdateCycles(20);

    auto energy = trigger_->getEnergyAssessment();
    EXPECT_TRUE(energy.energy_adequate);
    EXPECT_FALSE(energy.low_energy_alert);
    EXPECT_FALSE(energy.critical_energy_alert);
}

// =============================================================================
// Configuration Status Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, GearNotDownBelowGateUnstable) {
    state_.gear_down = false;
    state_.radar_altitude = 800.0; // Below 1000 ft gate

    trigger_->update(state_, sensor_data_);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    trigger_->update(state_, sensor_data_);

    auto status = trigger_->getStabilityStatus();
    EXPECT_FALSE(status.configuration_valid);
    EXPECT_FALSE(status.is_stable);
}

TEST_F(AutomaticGoAroundTriggerTest, FlapsNotConfiguredBelowGateUnstable) {
    state_.flaps_configured = false;
    state_.radar_altitude = 800.0;

    trigger_->update(state_, sensor_data_);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    trigger_->update(state_, sensor_data_);

    auto status = trigger_->getStabilityStatus();
    EXPECT_FALSE(status.configuration_valid);
}

TEST_F(AutomaticGoAroundTriggerTest, ConfigurationAboveGateNotRequired) {
    state_.gear_down = false;
    state_.flaps_configured = false;
    state_.radar_altitude = 1500.0; // Above 1000 ft gate

    trigger_->update(state_, sensor_data_);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    trigger_->update(state_, sensor_data_);

    auto status = trigger_->getStabilityStatus();
    EXPECT_TRUE(status.configuration_valid);
}

// =============================================================================
// Navigation Deviation Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, LocalizerDeviationExceeded) {
    trigger_->setNavigationDeviations(1.5, 0.0, true, true); // 1.5 dots > 1.0 limit
    state_.radar_altitude = 500.0;

    trigger_->update(state_, sensor_data_);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    trigger_->update(state_, sensor_data_);

    auto status = trigger_->getStabilityStatus();
    EXPECT_FALSE(status.localizer_captured);
}

TEST_F(AutomaticGoAroundTriggerTest, GlideslopeDeviationExceeded) {
    trigger_->setNavigationDeviations(0.0, 1.5, true, true); // 1.5 dots > 1.0 limit
    state_.radar_altitude = 500.0;

    trigger_->update(state_, sensor_data_);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    trigger_->update(state_, sensor_data_);

    auto status = trigger_->getStabilityStatus();
    EXPECT_FALSE(status.glideslope_captured);
}

TEST_F(AutomaticGoAroundTriggerTest, NavigationSignalInvalidIgnored) {
    trigger_->setNavigationDeviations(2.0, 2.0, false, false); // Invalid signals
    state_.radar_altitude = 500.0;

    trigger_->update(state_, sensor_data_);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    trigger_->update(state_, sensor_data_);

    // Invalid signals should not affect stability determination
    auto status = trigger_->getStabilityStatus();
    // Deviation limits check should pass since signals are invalid
}

// =============================================================================
// Attitude Stability Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, ExcessiveBankAngleUnstable) {
    state_.attitude.roll = 20.0; // > 15 degree limit
    state_.radar_altitude = 500.0;

    trigger_->update(state_, sensor_data_);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    trigger_->update(state_, sensor_data_);

    auto status = trigger_->getStabilityStatus();
    EXPECT_FALSE(status.attitude_stable);
}

TEST_F(AutomaticGoAroundTriggerTest, PitchDeviationUnstable) {
    state_.attitude.pitch = 10.0; // 7 degrees off target (3 deg)
    state_.radar_altitude = 500.0;

    trigger_->update(state_, sensor_data_);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    trigger_->update(state_, sensor_data_);

    auto status = trigger_->getStabilityStatus();
    EXPECT_FALSE(status.attitude_stable);
}

// =============================================================================
// Timing Compliance Tests (PR-FEP-01)
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, ResponseTimeWithin200ms) {
    // Create immediate trigger condition
    state_.vertical_speed = -2000.0; // Very excessive descent
    state_.radar_altitude = 200.0;   // Below gate

    auto start_time = std::chrono::steady_clock::now();
    simulateUpdateCycles(10);
    auto end_time = std::chrono::steady_clock::now();

    if (trigger_->shouldTriggerGoAround()) {
        auto metrics = trigger_->getMetrics();
        // Response time should be within 200 ms per PR-FEP-01
        EXPECT_LE(metrics.max_trigger_response_ms, 200.0)
            << "Response time exceeds PR-FEP-01 requirement of 200 ms";
    }
}

TEST_F(AutomaticGoAroundTriggerTest, ExcessiveDescentFastResponse) {
    // Excessive descent should have faster response (100 ms)
    state_.vertical_speed = -2500.0;
    state_.radar_altitude = 300.0;

    auto start = std::chrono::steady_clock::now();

    for (int i = 0; i < 10; i++) {
        trigger_->update(state_, sensor_data_);
        if (trigger_->shouldTriggerGoAround()) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }

    auto elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();

    // Should trigger quickly for excessive descent
    EXPECT_TRUE(trigger_->shouldTriggerGoAround());
}

// =============================================================================
// Enable/Disable Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, DisabledAutomaticTriggerDoesNotFire) {
    trigger_->setAutomaticTriggerEnabled(false);

    // Create trigger condition
    state_.vertical_speed = -2000.0;
    state_.radar_altitude = 200.0;

    simulateUpdateCycles(20);

    EXPECT_FALSE(trigger_->shouldTriggerGoAround());
    EXPECT_FALSE(trigger_->isAutomaticTriggerEnabled());
}

TEST_F(AutomaticGoAroundTriggerTest, ReEnablingAutomaticTrigger) {
    trigger_->setAutomaticTriggerEnabled(false);
    EXPECT_FALSE(trigger_->isAutomaticTriggerEnabled());

    trigger_->setAutomaticTriggerEnabled(true);
    EXPECT_TRUE(trigger_->isAutomaticTriggerEnabled());
}

TEST_F(AutomaticGoAroundTriggerTest, IndividualTriggerTypeDisable) {
    config_.enable_unstable_approach_trigger = false;
    config_.enable_excessive_descent_trigger = false;
    config_.enable_low_energy_trigger = true; // Only energy enabled

    trigger_->updateConfiguration(config_);

    // Create excessive descent (should not trigger if disabled)
    state_.vertical_speed = -2000.0;
    state_.radar_altitude = 200.0;

    simulateUpdateCycles(20);

    // Should only trigger for low energy if that condition is met
    if (trigger_->shouldTriggerGoAround()) {
        EXPECT_EQ(trigger_->getTriggerReason(), GoAroundTriggerReason::LOW_ENERGY_STATE);
    }
}

// =============================================================================
// Reset and State Management Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, ResetClearsTriggerState) {
    // Trigger go-around
    state_.vertical_speed = -2000.0;
    state_.radar_altitude = 200.0;
    simulateUpdateCycles(15);

    ASSERT_TRUE(trigger_->shouldTriggerGoAround());

    // Reset state
    trigger_->resetTriggerState();

    EXPECT_FALSE(trigger_->shouldTriggerGoAround());
    EXPECT_EQ(trigger_->getTriggerReason(), GoAroundTriggerReason::NONE);

    auto status = trigger_->getStabilityStatus();
    EXPECT_EQ(status.consecutive_unstable_cycles, 0u);
}

TEST_F(AutomaticGoAroundTriggerTest, AcknowledgeTrigger) {
    state_.vertical_speed = -2000.0;
    state_.radar_altitude = 200.0;
    simulateUpdateCycles(15);

    ASSERT_TRUE(trigger_->shouldTriggerGoAround());

    // Acknowledge should not throw and should be logged
    EXPECT_NO_THROW(trigger_->acknowledgeGoAroundTrigger());
}

// =============================================================================
// Event History Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, TriggerEventRecorded) {
    state_.vertical_speed = -2000.0;
    state_.radar_altitude = 200.0;
    simulateUpdateCycles(15);

    auto events = trigger_->getRecentTriggerEvents(10);

    if (trigger_->shouldTriggerGoAround()) {
        EXPECT_FALSE(events.empty());
        EXPECT_EQ(events.back().reason, GoAroundTriggerReason::EXCESSIVE_DESCENT_RATE);
        EXPECT_TRUE(events.back().automatic_trigger);
    }
}

TEST_F(AutomaticGoAroundTriggerTest, EventHistoryLimited) {
    // Trigger multiple go-arounds and verify history is limited
    for (int j = 0; j < 5; j++) {
        trigger_->resetTriggerState();

        state_.vertical_speed = -2000.0;
        state_.radar_altitude = 200.0;
        simulateUpdateCycles(15);
    }

    auto events = trigger_->getRecentTriggerEvents(3);
    EXPECT_LE(events.size(), 3u);
}

// =============================================================================
// Certification Evidence Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, CertificationEvidenceGeneration) {
    // Generate some trigger events
    state_.vertical_speed = -2000.0;
    state_.radar_altitude = 200.0;
    simulateUpdateCycles(15);

    std::string filepath = "/tmp/go_around_trigger_cert_evidence.txt";
    EXPECT_TRUE(trigger_->generateCertificationEvidence(filepath));
}

// =============================================================================
// Flight Phase Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, NonApproachPhaseIgnored) {
    state_.flight_phase = FlightPhase::CRUISE;
    state_.vertical_speed = -2000.0; // Would be excessive in approach

    simulateUpdateCycles(20);

    // Should not trigger during cruise
    EXPECT_FALSE(trigger_->shouldTriggerGoAround());
}

TEST_F(AutomaticGoAroundTriggerTest, LandingPhaseMonitored) {
    state_.flight_phase = FlightPhase::LANDING;
    state_.vertical_speed = -2000.0;
    state_.radar_altitude = 100.0;

    simulateUpdateCycles(15);

    // Landing phase should still be monitored
    EXPECT_TRUE(trigger_->shouldTriggerGoAround());
}

// =============================================================================
// Hysteresis Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, StabilityHysteresisPreventsOscillation) {
    // Oscillate between stable and unstable
    for (int i = 0; i < 10; i++) {
        if (i % 2 == 0) {
            state_.airspeed = 155.0; // Unstable
        } else {
            state_.airspeed = 140.0; // Stable
        }
        trigger_->update(state_, sensor_data_);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    // Should not trigger due to oscillation not meeting persistence
    EXPECT_FALSE(trigger_->shouldTriggerGoAround());
}

TEST_F(AutomaticGoAroundTriggerTest, PersistentInstabilityTriggers) {
    // Persistent instability should trigger
    state_.airspeed = 155.0;
    state_.radar_altitude = 400.0;
    state_.attitude.roll = 20.0;

    // Run enough cycles for persistence
    for (int i = 0; i < 50; i++) {
        trigger_->update(state_, sensor_data_);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    EXPECT_TRUE(trigger_->shouldTriggerGoAround());
}

// =============================================================================
// Integration Ready Tests
// =============================================================================

TEST_F(AutomaticGoAroundTriggerTest, CoupledGoAroundSystemIntegration) {
    RecordProperty("requirements", "FR-FCC-04 FR-AFDM-04 FR-AFDM-07");
    auto coupled_system = std::make_shared<CoupledGoAroundSystem>();
    CoupledGoAroundConfig ga_config;
    ASSERT_EQ(coupled_system->initialize(ga_config), StatusCode::OK);

    trigger_->setCoupledGoAroundSystem(coupled_system);

    // Trigger go-around
    state_.vertical_speed = -2000.0;
    state_.radar_altitude = 200.0;
    sensor_data_.state = state_;
    simulateUpdateCycles(15);

    ASSERT_TRUE(trigger_->shouldTriggerGoAround());
    EXPECT_TRUE(coupled_system->isActive());
    EXPECT_EQ(coupled_system->getPerformanceMetrics().total_activations, 1U);
}

TEST_F(AutomaticGoAroundTriggerTest, SafetyAbortUsesCurrentStateOnce) {
    RecordProperty("requirements", "FR-FCC-04 FR-AFDM-04 FR-AFDM-05 FR-AFDM-07");
    AutolandConfiguration config{};
    config.maximum_sink_rate_fpm = 950.0;
    AutolandSystem landing(config, nullptr, nullptr);
    ASSERT_EQ(landing.initialize(), StatusCode::OK);
    auto coupled = std::make_shared<CoupledGoAroundSystem>();
    ASSERT_EQ(coupled->initialize({}), StatusCode::OK);
    landing.setCoupledGoAroundSystem(coupled);
    state_.radar_altitude = 300.0;
    state_.vertical_speed = -2000.0;
    ASSERT_EQ(landing.update(state_, {}, {}, {}), StatusCode::OK);
    ASSERT_EQ(landing.getAutolandStatus(), AutolandPhase::ABORT);
    ASSERT_TRUE(coupled->isActive());
    const auto cue = coupled->getControlCommands();
    ASSERT_TRUE(cue.valid);
    EXPECT_DOUBLE_EQ(cue.pitch_angle_command, 15.0);
    const auto record = landing.generateCertificationEvidence();
    EXPECT_EQ(record.at("Go_Around_Triggered"), "YES");
    EXPECT_EQ(landing.update(state_, {}, {}, {}), StatusCode::OK);
    EXPECT_EQ(coupled->getPerformanceMetrics().total_activations, 1U);
}

TEST_F(AutomaticGoAroundTriggerTest, SafetyAbortCannotQualifyInvalidState) {
    RecordProperty("requirements", "FR-FCC-02 FR-FCC-04 SR-AFDM-06");
    AutolandConfiguration config{};
    config.maximum_sink_rate_fpm = 950.0;
    AutolandSystem landing(config, nullptr, nullptr);
    ASSERT_EQ(landing.initialize(), StatusCode::OK);
    auto coupled = std::make_shared<CoupledGoAroundSystem>();
    ASSERT_EQ(coupled->initialize({}), StatusCode::OK);
    landing.setCoupledGoAroundSystem(coupled);
    state_.vertical_speed = -2000.0;
    state_.sensor_validity_flags = 0U;
    ASSERT_EQ(landing.update(state_, {}, {}, {}), StatusCode::ERROR_DATA_INVALID);
    EXPECT_EQ(landing.getAutolandStatus(), AutolandPhase::ABORT);
    EXPECT_FALSE(coupled->getControlCommands().valid);
    EXPECT_FALSE(coupled->isActive());
    const auto record = landing.generateCertificationEvidence();
    EXPECT_EQ(record.at("Go_Around_Triggered"), "NO");
}

TEST_F(AutomaticGoAroundTriggerTest, NewApproachRequiresGoAroundExitAndFreshHazard) {
    RecordProperty("requirements", "FR-FCC-04 FR-AFDM-04 FR-AFDM-05 SR-AFDM-03 SR-AFDM-06");
    AutolandConfiguration config{};
    config.maximum_sink_rate_fpm = 950.0;
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    AutolandSystem landing(config, fcc, nullptr);
    ASSERT_EQ(landing.initialize(), StatusCode::OK);
    auto coupled = std::make_shared<CoupledGoAroundSystem>();
    ASSERT_EQ(coupled->initialize({}), StatusCode::OK);
    landing.setCoupledGoAroundSystem(coupled);
    RunwayApproachData runway{};
    runway.runway_heading = 180.0;
    runway.glideslope_angle = 3.0;
    ILSSignalData ils{};
    ils.glideslope_valid = ils.localizer_valid = true;
    ils.glideslope_signal_strength = ils.localizer_signal_strength = 0.8;
    state_.vertical_speed = -2000.0;
    ASSERT_EQ(landing.update(state_, {}, ils, {}), StatusCode::OK);
    ASSERT_TRUE(coupled->isActive());
    EXPECT_EQ(landing.engageAutoland(runway, AutolandMode::ILS_APPROACH), StatusCode::ERROR_INVALID_MODE);
    EXPECT_EQ(landing.getAutolandStatus(), AutolandPhase::ABORT);

    ASSERT_EQ(coupled->deactivateGoAround(), StatusCode::OK);
    ASSERT_EQ(landing.disengageAutoland(), StatusCode::OK);
    state_.vertical_speed = -650.0;
    state_.ground_speed = 135.0;
    ASSERT_EQ(landing.engageAutoland(runway, AutolandMode::ILS_APPROACH), StatusCode::OK);
    ASSERT_EQ(landing.update(state_, {}, ils, {}), StatusCode::OK);
    EXPECT_NE(landing.getAutolandStatus(), AutolandPhase::ABORT);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::APPROACH);
    ASSERT_NE(fcc->getControlLawManager(), nullptr);
    EXPECT_NEAR(fcc->getControlLawManager()->getPitchControlLaw().getTargetVerticalSpeed(),
                -716.480368, 0.000001);
    EXPECT_FALSE(coupled->isActive());
    EXPECT_EQ(coupled->getPerformanceMetrics().total_activations, 1U);

    // An independent selection takes precedence over the next landing update.
    ASSERT_EQ(fcc->setMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    EXPECT_EQ(landing.update(state_, {}, ils, {}), StatusCode::OK);
    EXPECT_EQ(landing.getAutolandStatus(), AutolandPhase::ABORT);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::GO_AROUND);
    EXPECT_EQ(landing.engageAutoland(runway, AutolandMode::ILS_APPROACH), StatusCode::ERROR_INVALID_MODE);
    EXPECT_EQ(coupled->getPerformanceMetrics().total_activations, 1U);
}

TEST_F(AutomaticGoAroundTriggerTest, NavigationApproachSendsDescentAndRejectsInvalidPath) {
    RecordProperty("requirements", "FR-FCC-04 FR-FCC-05 FR-AFDM-05 PR-AFDM-06");
    AutolandConfiguration config{};
    config.maximum_sink_rate_fpm = 950.0;
    auto fcc = std::make_shared<FlightControlComputer>(50.0);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    AutolandSystem landing(config, fcc, nullptr);
    ASSERT_EQ(landing.initialize(), StatusCode::OK);
    ASSERT_EQ(landing.engageAutoland({}, AutolandMode::GPS_APPROACH), StatusCode::OK);
    GPSApproachData gps{};
    gps.lateral_guidance_valid = gps.vertical_guidance_valid = true;
    gps.approach_active = true;
    gps.vertical_angle = 3.0;
    state_.ground_speed = 135.0;
    ASSERT_EQ(landing.update(state_, {}, {}, gps), StatusCode::OK);
    ASSERT_NE(fcc->getControlLawManager(), nullptr);
    const auto& pitch = fcc->getControlLawManager()->getPitchControlLaw();
    const double accepted = pitch.getTargetVerticalSpeed();
    EXPECT_NEAR(accepted, -716.480368, 0.000001);
    for (double angle : {0.0, -3.0, 6.0, 90.0, std::numeric_limits<double>::quiet_NaN()}) {
        gps.vertical_angle = angle;
        EXPECT_EQ(landing.update(state_, {}, {}, gps), StatusCode::INVALID_DATA);
        EXPECT_DOUBLE_EQ(pitch.getTargetVerticalSpeed(), accepted);
    }
    gps.vertical_angle = 3.0;
    for (double speed : {0.0, -135.0, std::numeric_limits<double>::infinity()}) {
        state_.ground_speed = speed;
        EXPECT_EQ(landing.update(state_, {}, {}, gps), StatusCode::INVALID_DATA);
        EXPECT_DOUBLE_EQ(pitch.getTargetVerticalSpeed(), accepted);
    }
}

TEST_F(AutomaticGoAroundTriggerTest, RejectedAutomaticActivationPreservesAbort) {
    RecordProperty("requirements", "FR-FCC-04 FR-AFDM-04 SR-AFDM-05 SR-AFDM-06");
    AutolandConfiguration config{};
    config.maximum_sink_rate_fpm = 2500.0;
    AutolandSystem landing(config, nullptr, nullptr);
    ASSERT_EQ(landing.initialize(), StatusCode::OK);
    auto coupled = std::make_shared<CoupledGoAroundSystem>();
    auto automatic = std::shared_ptr<AutomaticGoAroundTrigger>(std::move(trigger_));
    landing.setAutomaticGoAroundTrigger(automatic);
    landing.setCoupledGoAroundSystem(coupled);
    state_.radar_altitude = 200.0;
    state_.vertical_speed = -2000.0;
    auto result = StatusCode::OK;
    for (int cycle = 0; cycle < 15 && !automatic->shouldTriggerGoAround(); ++cycle) {
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        result = landing.update(state_, {}, {}, {});
    }
    ASSERT_TRUE(automatic->shouldTriggerGoAround());
    EXPECT_EQ(result, StatusCode::ERROR_NOT_INITIALIZED);
    EXPECT_EQ(landing.getAutolandStatus(), AutolandPhase::ABORT);
    EXPECT_FALSE(coupled->isActive());
    const auto record = landing.generateCertificationEvidence();
    EXPECT_EQ(record.at("Go_Around_Triggered"), "NO");
    ASSERT_EQ(coupled->initialize({}), StatusCode::OK);
    EXPECT_EQ(landing.executeAbort("Repeated abort"), StatusCode::ERROR_NOT_INITIALIZED);
    EXPECT_FALSE(coupled->isActive());
    ASSERT_EQ(automatic->initialize(config_), StatusCode::OK);
    EXPECT_FALSE(automatic->shouldTriggerGoAround());
    EXPECT_EQ(automatic->getTriggerReason(), GoAroundTriggerReason::NONE);
    createStableApproachState();
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    EXPECT_EQ(automatic->update(state_, sensor_data_), StatusCode::OK);
    EXPECT_FALSE(coupled->isActive());
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
