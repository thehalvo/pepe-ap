#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include "ap_types.h"
#include "logger.h"
#include "smooth_control_law_handover_validator.h"
#include "autopilot_flight_director_test_support.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <memory>
#include <chrono>
#include <future>
#include <limits>
#include <map>
#include <thread>

namespace ap {
namespace test {

TEST(DirectorPartitionTiming, IdleHandlersAcceptALaterModeRequest) {
    RecordProperty("requirements", "FR-AFDM-01 SR-AFDM-02 DR-AFDM-04");
    LogicalPartitionManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    constexpr auto id = LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL;
    constexpr auto privilege = PartitionPrivilege::CRITICAL_CONTROL;
    ASSERT_EQ(manager.executeInPartition(id, privilege, [] { return StatusCode::OK; }), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(10250));
    EXPECT_TRUE(manager.monitorPartitionHealth(id).is_responsive);
    EXPECT_TRUE(manager.monitorPartitionHealth(LogicalPartitionManager::MODE_MANAGEMENT).is_responsive);
    EXPECT_EQ(manager.executeInPartition(id, privilege, [&] {
        auto* current = manager.getCurrentPartitionContext();
        EXPECT_NE(current, nullptr);
        EXPECT_EQ(manager.executeInPartition(id, privilege, [] { return StatusCode::OK; }),
                  StatusCode::ERROR_TOO_FREQUENT);
        return StatusCode::OK;
    }), StatusCode::OK);
    EXPECT_EQ(manager.getCurrentPartitionContext(), nullptr);
}

TEST(DirectorPartitionTiming, OverdueRequestIsIsolatedDuringExecution) {
    RecordProperty("requirements", "SR-AFDM-02 DR-AFDM-04");
    LogicalPartitionManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    constexpr auto id = LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL;
    constexpr auto privilege = PartitionPrivilege::CRITICAL_CONTROL;
    std::promise<void> started;
    std::promise<void> release;
    auto begin = started.get_future();
    auto done = release.get_future();
    auto request = std::async(std::launch::async, [&] {
        return manager.executeInPartition(id, privilege, [&] {
            started.set_value();
            done.wait_for(std::chrono::seconds(2));
            return StatusCode::OK;
        });
    });
    ASSERT_EQ(begin.wait_for(std::chrono::seconds(1)), std::future_status::ready);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (manager.monitorPartitionHealth(id).is_responsive &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    const auto health = manager.monitorPartitionHealth(id);
    EXPECT_FALSE(health.is_responsive);
    EXPECT_FALSE(health.active_violations.empty());
    EXPECT_EQ(request.wait_for(std::chrono::milliseconds(0)), std::future_status::timeout);
    release.set_value();
    EXPECT_EQ(request.get(), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(manager.executeInPartition(id, privilege, [] { return StatusCode::OK; }),
              StatusCode::ERROR_INVALID_STATE);
    EXPECT_TRUE(manager.monitorPartitionHealth(LogicalPartitionManager::MODE_MANAGEMENT).is_responsive);
}

class AutopilotFlightDirectorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create flight director
        flight_director = std::make_unique<AutopilotFlightDirector>(createTestConfiguration());
        ASSERT_TRUE(flight_director != nullptr);

        // Initialize the flight director
        StatusCode status = flight_director->initialize();
        ASSERT_EQ(status, StatusCode::OK);
    }
    
    void TearDown() override {
        // Clean up
        flight_director.reset();
    }
    
    // Helper to create valid aircraft state
    static AircraftConfiguration createTestConfiguration() {
        AircraftConfiguration config;
        config.name = "Test Aircraft";
        config.max_altitude = 45000.0;
        config.max_pitch_angle = 25.0;
        config.envelope_limits.max_speed_knots = {350.0, 365.0};
        config.envelope_limits.max_pitch_up_deg = {20.0, 25.0};
        config.control_law_params.max_pitch_rate_deg_s = 3.0;
        config.control_law_params.max_roll_rate_deg_s = 5.0;
        config.stall_params.base_stall_speed_kts = 65.0;
        return config;
    }

    static AircraftState createValidAircraftState() {
        AircraftState state;
        state.timestamp = std::chrono::steady_clock::now();
        state.airspeed = 250.0;
        state.altitude = 10000.0;
        state.attitude.pitch = 2.5;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 45.0;
        state.angle_of_attack = 2.0;
        return state;
    }
    
    // Helper to create neutral pilot inputs
    static ControlCommands createNeutralPilotInputs() {
        ControlCommands cmds;
        cmds.elevator = 0.0;
        cmds.aileron = 0.0;
        cmds.rudder = 0.0;
        cmds.throttle = 0.0;
        return cmds;
    }
    
    // Helper to create override pilot inputs
    static ControlCommands createOverridePilotInputs() {
        ControlCommands cmds;
        cmds.elevator = 0.5;  // Above 0.3 threshold
        cmds.aileron = 0.0;
        cmds.rudder = 0.0;
        cmds.throttle = 0.0;
        return cmds;
    }

    std::unique_ptr<AutopilotFlightDirector> flight_director;
};

// Test initialization
TEST_F(AutopilotFlightDirectorTest, Initialization) {
    // Verify initial state
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_FALSE(flight_director->isModeArmed(AutopilotMode::ALTITUDE_HOLD));
    EXPECT_FALSE(flight_director->isModeArmed(AutopilotMode::HEADING_HOLD));
    EXPECT_FALSE(flight_director->isModeArmed(AutopilotMode::APPROACH));
    EXPECT_FALSE(flight_director->isModeArmed(AutopilotMode::GO_AROUND));
    EXPECT_FALSE(flight_director->isModeArmed(AutopilotMode::CLIMB));
    EXPECT_FALSE(flight_director->isModeArmed(AutopilotMode::DESCENT));
    
    // Initial annunciations should be empty
    auto annunciations = flight_director->getModeAnnunciations();
    EXPECT_TRUE(annunciations.empty());
}

TEST_F(AutopilotFlightDirectorTest, ScheduledInputSnapshotAcceptsValidPilotControls) {
    AircraftState state = createValidAircraftState();
    state.timestamp = std::chrono::steady_clock::now();
    const ControlCommands pilot_input = createNeutralPilotInputs();

    EXPECT_EQ(
        flight_director->updateScheduledInputSnapshot(state, pilot_input),
        StatusCode::OK);
}

TEST_F(AutopilotFlightDirectorTest, ScheduledSnapshotCachesValidationForTheAcceptedSample) {
    RecordProperty("requirements", "IR-AFDM-06 SR-FCC-03 DR-SIF-01");
    AircraftState state = createValidAircraftState();
    state.timestamp = std::chrono::steady_clock::now();

    ASSERT_EQ(
        flight_director->updateScheduledInputSnapshot(state, createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_TRUE(flight_director->areSensorInputsValid());
    EXPECT_GT(flight_director->getSensorDataConfidence(), 0.0);

    AircraftState invalid_state = state;
    invalid_state.timestamp = std::chrono::steady_clock::now();
    invalid_state.airspeed = 700.0;
    EXPECT_EQ(
        flight_director->updateScheduledInputSnapshot(
            invalid_state, createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_FALSE(flight_director->areSensorInputsValid());
    EXPECT_DOUBLE_EQ(
        flight_director->getSensorDataConfidence(),
        flight_director->getSensorInputValidator()->getLastValidationResult().overall_confidence);

    AircraftState recovered_state = createValidAircraftState();
    recovered_state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(
        flight_director->updateScheduledInputSnapshot(
            recovered_state, createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_TRUE(flight_director->areSensorInputsValid());
    EXPECT_GT(flight_director->getSensorDataConfidence(), 0.0);
}

TEST_F(AutopilotFlightDirectorTest, ScheduledSnapshotRejectsExpiredFusedMeasurement) {
    RecordProperty("requirements", "IR-AFDM-06 SR-FCC-03");
    AircraftState state = createValidAircraftState();
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(60);
    state.oldest_contributing_sample = state.timestamp;

    EXPECT_EQ(
        flight_director->updateScheduledInputSnapshot(state, createNeutralPilotInputs()),
        StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_FALSE(flight_director->areSensorInputsValid());
    EXPECT_DOUBLE_EQ(flight_director->getSensorDataConfidence(), 0.0);
}

TEST_F(AutopilotFlightDirectorTest, ScheduledInputSnapshotRejectsInvalidPilotControls) {
    const AircraftState state = createValidAircraftState();
    ControlCommands pilot_input = createNeutralPilotInputs();

    pilot_input.elevator = 1.01;
    EXPECT_EQ(
        flight_director->updateScheduledInputSnapshot(state, pilot_input),
        StatusCode::ERROR_INVALID_PARAMETER);

    pilot_input = createNeutralPilotInputs();
    pilot_input.aileron = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(
        flight_director->updateScheduledInputSnapshot(state, pilot_input),
        StatusCode::ERROR_INVALID_PARAMETER);
}

// Test mode engagement
TEST_F(AutopilotFlightDirectorTest, ModeEngagement) {
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, createValidAircraftState(), createNeutralPilotInputs()),
        StatusCode::OK);
    // Try to engage valid modes
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Disengage and try another mode
    EXPECT_EQ(flight_director->disengageAll(), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::HEADING_HOLD);
}

TEST_F(AutopilotFlightDirectorTest, DirectEngagementRequiresCurrentSensorSample) {
    RecordProperty("requirements", "FR-AFDM-01 IR-AFDM-06 SR-AFDM-06");
    AutopilotFlightDirector unseeded_director(createTestConfiguration());
    ASSERT_EQ(unseeded_director.initialize(), StatusCode::OK);
    EXPECT_FALSE(unseeded_director.areSensorInputsValid());
    EXPECT_DOUBLE_EQ(unseeded_director.getSensorDataConfidence(), 0.0);

    EXPECT_EQ(
        unseeded_director.engageMode(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(unseeded_director.getActiveMode(), AutopilotMode::NONE);
}

TEST_F(AutopilotFlightDirectorTest, ScheduledSnapshotRejectsBadTimesBeforeUse) {
    RecordProperty("requirements", "FR-AFDM-01 IR-AFDM-06 SR-AFDM-06");
    const auto now = std::chrono::steady_clock::now();
    for (const auto timestamp : {TimePoint::min(), TimePoint{}, now - std::chrono::seconds(1),
                                 now + std::chrono::seconds(1)}) {
        auto state = createValidAircraftState();
        state.timestamp = timestamp;
        EXPECT_EQ(flight_director->updateScheduledInputSnapshot(state, createNeutralPilotInputs()),
                  StatusCode::ERROR_TIMING_VIOLATION);
        EXPECT_FALSE(flight_director->areSensorInputsValid());
        EXPECT_EQ(flight_director->requestModeChange(AutopilotMode::ALTITUDE_HOLD),
                  StatusCode::ERROR_INVALID_STATE);
        EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    }
    ASSERT_EQ(flight_director->updateScheduledInputSnapshot(
                  createValidAircraftState(), createNeutralPilotInputs()), StatusCode::OK);
    EXPECT_EQ(flight_director->requestModeChange(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
}

TEST_F(AutopilotFlightDirectorTest, PartitionedEngagementUsesTheSameMeasurementInterlock) {
    RecordProperty("requirements", "FR-AFDM-01 SR-AFDM-02 SR-AFDM-06");
    EXPECT_EQ(flight_director->engageModeARINC653(AutopilotMode::ALTITUDE_HOLD),
              StatusCode::ERROR_INVALID_STATE);
    ASSERT_EQ(flight_director->initializeARINC653Partitioning(false), StatusCode::OK);
    EXPECT_EQ(flight_director->engageModeARINC653(AutopilotMode::ALTITUDE_HOLD),
              StatusCode::ERROR_INVALID_STATE);
    ASSERT_EQ(submitCurrentAircraftState(
        *flight_director, createValidAircraftState(), createNeutralPilotInputs()), StatusCode::OK);
    EXPECT_EQ(flight_director->engageModeARINC653(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
}

TEST_F(AutopilotFlightDirectorTest, DirectEngagementRejectsStaleAndFutureSamples) {
    RecordProperty("requirements", "FR-AFDM-01 IR-AFDM-06 SR-AFDM-06");
    AutopilotFlightDirector director(createTestConfiguration());
    ASSERT_EQ(director.initialize(), StatusCode::OK);

    AircraftState stale_state = createValidAircraftState();
    stale_state.timestamp = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    director.processInputs(stale_state, createNeutralPilotInputs());
    EXPECT_EQ(
        director.engageMode(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::ERROR_INVALID_STATE);

    AircraftState future_state = createValidAircraftState();
    future_state.timestamp = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    director.processInputs(future_state, createNeutralPilotInputs());
    EXPECT_EQ(
        director.engageMode(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::ERROR_INVALID_STATE);

    AircraftState recovered_state = createValidAircraftState();
    recovered_state.timestamp = std::chrono::steady_clock::now();
    EXPECT_EQ(director.processInputs(recovered_state, createNeutralPilotInputs()), StatusCode::OK);
    EXPECT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
}

TEST_F(AutopilotFlightDirectorTest, InvalidDuplicateSnapshotCannotReuseAcceptedFusedSample) {
    AutopilotFlightDirector director(createTestConfiguration());
    ASSERT_EQ(director.initialize(), StatusCode::OK);

    AircraftState state = createValidAircraftState();
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(4);
    state.oldest_contributing_sample = state.timestamp;
    ASSERT_EQ(director.processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    AircraftState duplicate_invalid = state;
    duplicate_invalid.sensor_validity_flags = 0U;
    EXPECT_EQ(
        director.updateScheduledInputSnapshot(duplicate_invalid, createNeutralPilotInputs()),
        StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(
        director.engageMode(AutopilotMode::HEADING_HOLD),
        StatusCode::ERROR_INVALID_STATE);

    AircraftState recovered = state;
    recovered.timestamp = std::chrono::steady_clock::now();
    recovered.oldest_contributing_sample = recovered.timestamp;
    ASSERT_EQ(director.processInputs(recovered, createNeutralPilotInputs()), StatusCode::OK);
    EXPECT_EQ(director.engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
}

TEST_F(AutopilotFlightDirectorTest, InvalidOlderSampleCannotReuseAcceptedFusedSample) {
    AutopilotFlightDirector director(createTestConfiguration());
    ASSERT_EQ(director.initialize(), StatusCode::OK);

    AircraftState state = createValidAircraftState();
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(4);
    state.oldest_contributing_sample = state.timestamp;
    ASSERT_EQ(director.processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    AircraftState newer = state;
    newer.timestamp = std::chrono::steady_clock::now();
    newer.oldest_contributing_sample = newer.timestamp;
    ASSERT_EQ(director.processInputs(newer, createNeutralPilotInputs()), StatusCode::OK);

    AircraftState older_invalid = state;
    older_invalid.sensor_validity_flags = 0U;
    EXPECT_EQ(
        director.processInputs(older_invalid, createNeutralPilotInputs()),
        StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(
        director.engageMode(AutopilotMode::HEADING_HOLD),
        StatusCode::ERROR_INVALID_STATE);
}

TEST_F(AutopilotFlightDirectorTest, CachedApprovalExpiresBeforeASecondSelection) {
    RecordProperty("requirements", "FR-AFDM-01 IR-AFDM-06 SR-AFDM-06");
    auto state = createValidAircraftState();
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->disengageAll(), StatusCode::OK);

    const auto max_age = std::chrono::duration<double, std::milli>(
        flight_director->getSensorInputValidator()->getConfig().max_data_age_ms);
    ASSERT_TRUE(flight_director->areSensorInputsValid());
    std::this_thread::sleep_until(state.timestamp + max_age + std::chrono::milliseconds(1));
    EXPECT_FALSE(flight_director->areSensorInputsValid());
    EXPECT_DOUBLE_EQ(flight_director->getSensorDataConfidence(), 0.0);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD),
              StatusCode::ERROR_INVALID_STATE);
    EXPECT_FALSE(flight_director->areSensorInputsValid());
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);

    ASSERT_EQ(submitCurrentAircraftState(*flight_director, state), StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
}

TEST_F(AutopilotFlightDirectorTest, FutureFusedSampleDoesNotBlockCurrentRecovery) {
    AutopilotFlightDirector director(createTestConfiguration());
    ASSERT_EQ(director.initialize(), StatusCode::OK);

    AircraftState state = createValidAircraftState();
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(4);
    state.oldest_contributing_sample = state.timestamp;
    ASSERT_EQ(director.processInputs(state, createNeutralPilotInputs()), StatusCode::OK);

    AircraftState future = state;
    future.timestamp = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    future.oldest_contributing_sample = future.timestamp;
    EXPECT_EQ(
        director.processInputs(future, createNeutralPilotInputs()),
        StatusCode::ERROR_INVALID_STATE);

    AircraftState recovered = state;
    recovered.timestamp = std::chrono::steady_clock::now();
    recovered.oldest_contributing_sample = recovered.timestamp;
    ASSERT_EQ(director.processInputs(recovered, createNeutralPilotInputs()), StatusCode::OK);
    EXPECT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
}

TEST_F(AutopilotFlightDirectorTest, RejectedDirectSelectionClearsOlderQueuedRequest) {
    AutopilotFlightDirector director(createTestConfiguration());
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(
        director.requestModeEngagement(AutopilotMode::HEADING_HOLD),
        StatusCode::OK);

    EXPECT_EQ(
        director.engageMode(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
}

TEST_F(AutopilotFlightDirectorTest, DisconnectCancelsSelectionWaitingForFirstMeasurement) {
    RecordProperty("requirements", "FR-AFDM-01 FR-AFDM-06 SR-AFDM-06");
    AutopilotFlightDirector director(createTestConfiguration());
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.requestModeEngagement(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    EXPECT_EQ(director.processTimingEnforcement(), StatusCode::ERROR_INVALID_STATE);
    ASSERT_EQ(director.disengageAll(), StatusCode::OK);
    ASSERT_EQ(submitCurrentAircraftState(
        director, createValidAircraftState(), createNeutralPilotInputs()), StatusCode::OK);
    EXPECT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
}

TEST_F(AutopilotFlightDirectorTest, InvalidMeasurementCannotReuseLastAcceptedSample) {
    RecordProperty("requirements", "FR-AFDM-01 IR-AFDM-06 SR-AFDM-06");
    AircraftState approach_state = createValidAircraftState();
    approach_state.flight_phase = FlightPhase::APPROACH;
    approach_state.nav_valid = true;
    approach_state.approach_captured = true;
    approach_state.altitude = 800.0;
    approach_state.airspeed = 130.0;
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, approach_state, createNeutralPilotInputs()),
        StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    AircraftState invalid_state = approach_state;
    invalid_state.sensor_validity_flags = 0U;
    EXPECT_EQ(
        submitCurrentAircraftState(
            *flight_director, invalid_state, createNeutralPilotInputs()),
        StatusCode::ERROR_INVALID_STATE);
    const auto validations_after_invalid =
        flight_director->getSensorInputValidator()->getStatistics().total_validations;
    EXPECT_EQ(
        flight_director->engageMode(AutopilotMode::HEADING_HOLD),
        StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(
        flight_director->getSensorInputValidator()->getStatistics().total_validations,
        validations_after_invalid);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    const auto reversion_history = flight_director->getModeReversionHistory();
    ASSERT_EQ(reversion_history.size(), 1U);
    EXPECT_EQ(reversion_history[0].failure_type,
              SystemFailureType::AIRCRAFT_STATE_UNAVAILABLE);
    EXPECT_EQ(reversion_history[0].to_mode, AutopilotMode::NONE);
    EXPECT_TRUE(reversion_history[0].successful);

    ASSERT_EQ(flight_director->disengageAll(), StatusCode::OK);
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, approach_state, createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
}

TEST_F(AutopilotFlightDirectorTest, FusedCaptureRequiresBothValidatedReceiverAxes) {
    RecordProperty("requirements", "FR-AFDM-04 FR-AFDM-08 SR-AFDM-06");
    auto state = createValidAircraftState();
    state.flight_phase = FlightPhase::APPROACH;
    state.airspeed = state.ground_speed = 140.0;
    state.altitude = state.radar_altitude = state.radio_altitude = 2000.0;
    state.temperature_c = 11.0;
    state.heading = state.track = state.attitude.yaw;
    state.track_valid = true;
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.sensor_status.airspeed_primary_valid = true;
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.updateAggregateStatus();
    auto submit = [&] {
        state.timestamp = state.oldest_contributing_sample = std::chrono::steady_clock::now();
        return flight_director->processInputs(state, {});
    };
    state.approach_captured = true;
    state.nav_valid = true;
    ASSERT_EQ(submit(), StatusCode::OK);
    EXPECT_NE(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    state.localizer_captured = true;
    ASSERT_EQ(submit(), StatusCode::OK);
    EXPECT_NE(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    state.glideslope_captured = true;
    state.nav_valid = false;
    ASSERT_EQ(submit(), StatusCode::OK);
    EXPECT_NE(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    state.nav_valid = true;
    state.approach_captured = false;
    ASSERT_EQ(submit(), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    state.glideslope_captured = false;
    state.approach_captured = true;
    ASSERT_EQ(submit(), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::GO_AROUND);
    const auto history = flight_director->getModeReversionHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history.front().failure_type, SystemFailureType::APPROACH_CAPTURE_LOST);
}

TEST_F(AutopilotFlightDirectorTest, DirectCaptureCannotOverrideNavigationFailure) {
    RecordProperty("requirements", "FR-AFDM-08 SR-AFDM-06");
    auto state = createValidAircraftState();
    state.flight_phase = FlightPhase::APPROACH;
    state.airspeed = 140.0;
    state.altitude = state.radar_altitude = 2000.0;
    state.approach_captured = true;
    ASSERT_EQ(submitCurrentAircraftState(*flight_director, state), StatusCode::OK);
    EXPECT_NE(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    state.nav_valid = true;
    ASSERT_EQ(submitCurrentAircraftState(*flight_director, state), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    state.nav_valid = false;
    ASSERT_EQ(submitCurrentAircraftState(*flight_director, state), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::GO_AROUND);
}

TEST_F(AutopilotFlightDirectorTest, CaptureLossDisengagesWhenGoAroundIsBlocked) {
    RecordProperty("requirements", "FR-AFDM-08 SR-AFDM-06");
    auto state = createValidAircraftState();
    state.flight_phase = FlightPhase::APPROACH;
    state.airspeed = 75.0;
    state.altitude = state.radar_altitude = 2000.0;
    state.nav_valid = true;
    state.approach_captured = true;
    ASSERT_EQ(submitCurrentAircraftState(*flight_director, state), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    state.approach_captured = false;
    EXPECT_NE(submitCurrentAircraftState(*flight_director, state), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_FALSE(flight_director->getFlightDirectorCueSnapshot().fresh);
}

TEST_F(AutopilotFlightDirectorTest, InterlockReceivesCurrentSensorState) {
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, createValidAircraftState(), createNeutralPilotInputs()),
        StatusCode::OK);
    AircraftState observed_state;
    bool state_observed = false;

    ModePrecondition state_observer{};
    state_observer.type = PreconditionType::SENSOR_VALIDITY;
    state_observer.required = true;
    state_observer.description = "Observe submitted engagement state";
    state_observer.custom_validator = [&](const AircraftState& state) {
        observed_state = state;
        state_observed = true;
        return true;
    };

    ASSERT_NE(flight_director->getModeEngagementInterlock(), nullptr);
    ASSERT_EQ(
        flight_director->getModeEngagementInterlock()->addModePrecondition(
            AutopilotMode::ALTITUDE_HOLD, state_observer),
        StatusCode::OK);

    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_TRUE(state_observed);
    EXPECT_DOUBLE_EQ(observed_state.airspeed, 250.0);
    EXPECT_DOUBLE_EQ(observed_state.altitude, 10000.0);
    EXPECT_FALSE(observed_state.nav_valid);
    EXPECT_EQ(observed_state.sensor_validity_flags, 0xFFFFU);
    EXPECT_EQ(observed_state.flight_phase, FlightPhase::CRUISE);
}

TEST_F(AutopilotFlightDirectorTest, DeferredEngagementWaitsForCurrentSensorSample) {
    AutopilotFlightDirector unseeded_director(createTestConfiguration());
    ASSERT_EQ(unseeded_director.initialize(), StatusCode::OK);
    ASSERT_EQ(
        unseeded_director.requestModeEngagement(AutopilotMode::HEADING_HOLD),
        StatusCode::OK);
    EXPECT_EQ(
        unseeded_director.processTimingEnforcement(),
        StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(unseeded_director.getActiveMode(), AutopilotMode::NONE);

    ASSERT_EQ(
        submitCurrentAircraftState(
            unseeded_director, createValidAircraftState(), createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_EQ(unseeded_director.processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(unseeded_director.getActiveMode(), AutopilotMode::HEADING_HOLD);
}

TEST_F(AutopilotFlightDirectorTest, DeferredEngagementWaitsForAnEligibleMeasuredPhase) {
    RecordProperty("requirements", "FR-AFDM-04 SR-AFDM-06");
    AutopilotFlightDirector director(createTestConfiguration());
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.requestModeEngagement(AutopilotMode::APPROACH), StatusCode::OK);
    EXPECT_EQ(director.processTimingEnforcement(), StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);

    AircraftState state = createValidAircraftState();
    state.flight_phase = FlightPhase::CRUISE;
    ASSERT_EQ(
        director.updateScheduledInputSnapshot(state, createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_EQ(director.processTimingEnforcement(), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);

    ASSERT_EQ(director.requestModeEngagement(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
}

TEST_F(AutopilotFlightDirectorTest, ScheduledRequestUsesMeasuredFlightPhase) {
    AutopilotFlightDirector director(createTestConfiguration());
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(
        director.requestModeEngagement(AutopilotMode::HEADING_HOLD),
        StatusCode::OK);
    AircraftState state = createValidAircraftState();
    state.flight_phase = FlightPhase::APPROACH;
    ASSERT_EQ(
        director.updateScheduledInputSnapshot(state, createNeutralPilotInputs()),
        StatusCode::OK);

    EXPECT_EQ(
        director.requestModeEngagement(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
}

TEST_F(AutopilotFlightDirectorTest, DirectEngagementUsesMeasuredPhaseForDifferentModes) {
    RecordProperty("requirements", "FR-AFDM-04 SR-AFDM-06");
    AircraftState state = createValidAircraftState();
    state.flight_phase = FlightPhase::APPROACH;
    state.nav_valid = true;
    state.approach_captured = true;
    state.altitude = 5000.0;
    state.airspeed = 180.0;
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(
        flight_director->updateScheduledInputSnapshot(state, createNeutralPilotInputs()),
        StatusCode::OK);

    EXPECT_EQ(
        flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::APPROACH);
}

TEST_F(AutopilotFlightDirectorTest, RepeatedModeRequestsStillCheckPhaseAndInvalidPhaseAllowsNone) {
    RecordProperty("requirements", "FR-AFDM-04 SR-AFDM-06");
    AircraftState state = createValidAircraftState();
    state.flight_phase = FlightPhase::CRUISE;
    state.altitude = 5000.0;
    state.airspeed = 180.0;
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(
        flight_director->updateScheduledInputSnapshot(state, createNeutralPilotInputs()),
        StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    state.flight_phase = FlightPhase::APPROACH;
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(
        flight_director->updateScheduledInputSnapshot(state, createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_EQ(
        flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);

    state.flight_phase = static_cast<FlightPhase>(255U);
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(
        flight_director->updateScheduledInputSnapshot(state, createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_EQ(
        flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::NONE), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
}

TEST_F(AutopilotFlightDirectorTest, PublicEligibilityChecksRequireAcceptedMeasurementsAndMatchPhaseMatrix) {
    RecordProperty("requirements", "FR-AFDM-04 SR-AFDM-06");
    AutopilotFlightDirector unseeded_director(createTestConfiguration());
    ASSERT_EQ(unseeded_director.initialize(), StatusCode::OK);
    AircraftState unavailable_state = createValidAircraftState();
    const auto unavailable_interlock = unseeded_director.evaluateEngagementInterlocks(
        AutopilotMode::APPROACH, unavailable_state);
    EXPECT_FALSE(unavailable_interlock.engagement_permitted);
    EXPECT_EQ(unavailable_interlock.status, InterlockStatus::BLOCKED_SYSTEM_FAULT);
    EXPECT_TRUE(unseeded_director.checkFlightPhaseConflict(AutopilotMode::APPROACH).conflict_detected);
    EXPECT_TRUE(unseeded_director.evaluateEngagementInterlocks(
        AutopilotMode::NONE, unavailable_state).engagement_permitted);

    ASSERT_EQ(flight_director->enableFormalStateMachine(false), StatusCode::OK);
    AircraftState state = createValidAircraftState();
    state.flight_phase = FlightPhase::APPROACH;
    state.nav_valid = true;
    state.approach_captured = true;
    state.altitude = 5000.0;
    state.airspeed = 180.0;
    ASSERT_EQ(
        flight_director->processInputs(state, createNeutralPilotInputs()),
        StatusCode::OK);

    const auto approach = flight_director->evaluateEngagementInterlocks(
        AutopilotMode::APPROACH, state);
    EXPECT_TRUE(approach.engagement_permitted);
    EXPECT_EQ(approach.current_phase, FlightPhase::APPROACH);

    const auto heading = flight_director->evaluateEngagementInterlocks(
        AutopilotMode::HEADING_HOLD, state);
    EXPECT_FALSE(heading.engagement_permitted);
    EXPECT_EQ(heading.status, InterlockStatus::BLOCKED_FLIGHT_PHASE);
    EXPECT_TRUE(flight_director->checkFlightPhaseConflict(
        AutopilotMode::HEADING_HOLD).conflict_detected);
    EXPECT_FALSE(flight_director->checkFlightPhaseConflict(
        AutopilotMode::APPROACH).conflict_detected);

    AircraftState stale_state = state;
    stale_state.timestamp -= std::chrono::seconds(1);
    const auto stale = flight_director->evaluateEngagementInterlocks(
        AutopilotMode::APPROACH, stale_state);
    EXPECT_FALSE(stale.engagement_permitted);
    EXPECT_EQ(stale.status, InterlockStatus::BLOCKED_SYSTEM_FAULT);
}

TEST_F(AutopilotFlightDirectorTest, DisengagementIsAvailableOutsideFlightEnvelope) {
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, createValidAircraftState(), createNeutralPilotInputs()),
        StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);

    AircraftState state = createValidAircraftState();
    state.attitude.roll = 35.0;
    EXPECT_EQ(
        submitCurrentAircraftState(*flight_director, state, createNeutralPilotInputs()),
        StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::NONE), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
}

// Test mode arming
TEST_F(AutopilotFlightDirectorTest, ModeArming) {
    // Arm the altitude hold mode
    EXPECT_EQ(flight_director->armMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_TRUE(flight_director->isModeArmed(AutopilotMode::ALTITUDE_HOLD));
    
    // Verify annunciation is updated correctly
    auto annunciations = flight_director->getModeAnnunciations();
    EXPECT_EQ(annunciations.size(), 1);
    if (annunciations.size() > 0) {
        EXPECT_EQ(annunciations[0].mode, AutopilotMode::ALTITUDE_HOLD);
        EXPECT_TRUE(annunciations[0].armed);
        EXPECT_FALSE(annunciations[0].active);
    }
    
    // Test that NONE mode cannot be armed
    EXPECT_EQ(flight_director->armMode(AutopilotMode::NONE), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(AutopilotFlightDirectorTest, CurrentStatePublishesAxisAndArmedModes) {
    EXPECT_EQ(flight_director->armMode(AutopilotMode::ALTITUDE_HOLD),
              StatusCode::OK);
    EXPECT_EQ(flight_director->armMode(AutopilotMode::HEADING_HOLD),
              StatusCode::OK);

    AutopilotState state = flight_director->getCurrentState();
    EXPECT_EQ(state.current_mode, AutopilotMode::NONE);
    EXPECT_EQ(state.lateral_mode, AutopilotMode::NONE);
    EXPECT_EQ(state.vertical_mode, AutopilotMode::NONE);
    EXPECT_EQ(state.armed_lateral_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(state.armed_vertical_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(state.mode_transition_in_progress);

    AircraftState approach_state = createValidAircraftState();
    approach_state.flight_phase = FlightPhase::APPROACH;
    approach_state.nav_valid = true;
    approach_state.approach_captured = true;
    approach_state.altitude = 3000.0;
    approach_state.airspeed = 180.0;
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, approach_state, createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::APPROACH),
              StatusCode::OK);
    state = flight_director->getCurrentState();
    EXPECT_EQ(state.current_mode, AutopilotMode::APPROACH);
    EXPECT_EQ(state.lateral_mode, AutopilotMode::APPROACH);
    EXPECT_EQ(state.vertical_mode, AutopilotMode::APPROACH);
}

// Test mode transitions
TEST_F(AutopilotFlightDirectorTest, ModeTransitions) {
    AircraftState state = createValidAircraftState();
    state.altitude = 3000.0;
    state.airspeed = 180.0;
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, state, createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::HEADING_HOLD);

    state.flight_phase = FlightPhase::APPROACH;
    state.nav_valid = true;
    state.approach_captured = true;
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, state, createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::APPROACH);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::GO_AROUND);

    EXPECT_EQ(flight_director->disengageAll(), StatusCode::OK);
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, state, createNeutralPilotInputs()),
        StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    EXPECT_EQ(
        flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::APPROACH);
}

// Test automatic mode transitions based on aircraft state
TEST_F(AutopilotFlightDirectorTest, AutomaticModeTransitions) {
    // Set target altitude
    EXPECT_EQ(flight_director->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);

    AircraftState state = createValidAircraftState();
    state.flight_phase = FlightPhase::CLIMB;
    state.altitude = 9500.0;
    state.airspeed = 250.0;
    state.attitude.pitch = 8.8;
    state.vertical_speed = 3000.0;
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, state, createNeutralPilotInputs()),
        StatusCode::OK);
    
    // Engage climb mode
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::CLIMB), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::CLIMB);
    
    // Process the same measured state below the target altitude
    EXPECT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    
    // Mode should still be CLIMB since we haven't reached target
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::CLIMB);
    
    // Approach the target using valid one second sensor updates.
    for (int step = 1; step <= 9; ++step) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        state.timestamp = std::chrono::steady_clock::now();
        state.altitude = 9500.0 + 50.0 * step;
        state.airspeed = 250.0 - 0.1 * step;
        state.vertical_speed = 3000.0;
        state.attitude.pitch = 8.8;
        state.pitch_rate = 0.0;
        EXPECT_EQ(
            flight_director->processInputs(state, createNeutralPilotInputs()),
            StatusCode::OK);
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));
    state.timestamp = std::chrono::steady_clock::now();
    state.airspeed = 249.0;
    state.vertical_speed = 0.0;
    state.attitude.pitch = 4.0;
    state.pitch_rate = -4.8;
    EXPECT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    
    // Mode should have automatically transitioned to ALTITUDE_HOLD
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Test for DESCENT mode
    EXPECT_EQ(flight_director->disengageAll(), StatusCode::OK);
    EXPECT_EQ(flight_director->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 9000.0), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::seconds(1));
    state.flight_phase = FlightPhase::DESCENT;
    state.airspeed = 249.1;
    state.attitude.pitch = 0.0;
    state.pitch_rate = -4.0;
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::DESCENT), StatusCode::OK);
    
    // Mode should still be DESCENT
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::DESCENT);
    
    // Descend with valid one second sensor updates.
    for (int step = 1; step <= 18; ++step) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        state.timestamp = std::chrono::steady_clock::now();
        state.altitude = 9950.0 - 50.0 * step;
        state.airspeed = 249.1 + 0.1 * step;
        state.vertical_speed = -3000.0;
        state.attitude.pitch = -4.8;
        state.pitch_rate = step == 1 ? -4.8 : 0.0;
        EXPECT_EQ(
            flight_director->processInputs(state, createNeutralPilotInputs()),
            StatusCode::OK);
    }
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::DESCENT);
    std::this_thread::sleep_for(std::chrono::seconds(1));
    state.timestamp = std::chrono::steady_clock::now();
    state.airspeed += 0.1;
    state.vertical_speed = 0.0;
    state.attitude.pitch = 0.0;
    state.pitch_rate = 4.8;
    ASSERT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
}

// Test mode targets
TEST_F(AutopilotFlightDirectorTest, ModeTargets) {
    // Set and verify mode targets
    EXPECT_EQ(flight_director->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 15000.0), StatusCode::OK);
    EXPECT_DOUBLE_EQ(flight_director->getModeTarget(AutopilotMode::ALTITUDE_HOLD), 15000.0);
    
    EXPECT_EQ(flight_director->setModeTarget(AutopilotMode::HEADING_HOLD, 270.0), StatusCode::OK);
    EXPECT_DOUBLE_EQ(flight_director->getModeTarget(AutopilotMode::HEADING_HOLD), 270.0);
    
    // Cannot set target for NONE mode
    EXPECT_EQ(flight_director->setModeTarget(AutopilotMode::NONE, 0.0), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(AutopilotFlightDirectorTest, ModeTargetRangeIsValidated) {
    EXPECT_EQ(
        flight_director->setModeTarget(AutopilotMode::HEADING_HOLD, 360.0),
        StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(
        flight_director->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 45001.0),
        StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(
        flight_director->setModeTarget(AutopilotMode::CLIMB, 50001.0),
        StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(AutopilotFlightDirectorTest, ModeTargetSourceAndTimestampAreValidated) {
    const auto now = std::chrono::steady_clock::now();

    ModeTarget unknown_source;
    unknown_source.value = 180.0;
    unknown_source.source = ModeTargetSource::UNKNOWN;
    unknown_source.timestamp = now;
    const auto source_result = flight_director->validateModeTarget(
        AutopilotMode::HEADING_HOLD,
        unknown_source);
    EXPECT_FALSE(source_result.valid);
    EXPECT_EQ(source_result.status, ModeTargetValidity::INVALID_SOURCE);

    ModeTarget stale_target;
    stale_target.value = 180.0;
    stale_target.source = ModeTargetSource::FMS;
    stale_target.timestamp = now - std::chrono::seconds(2);
    const auto stale_result = flight_director->validateModeTarget(
        AutopilotMode::HEADING_HOLD,
        stale_target);
    EXPECT_FALSE(stale_result.valid);
    EXPECT_EQ(stale_result.status, ModeTargetValidity::STALE);

    ModeTarget future_target;
    future_target.value = 180.0;
    future_target.source = ModeTargetSource::FMS;
    future_target.timestamp = now + std::chrono::seconds(1);
    const auto future_result = flight_director->validateModeTarget(
        AutopilotMode::HEADING_HOLD,
        future_target);
    EXPECT_FALSE(future_result.valid);
    EXPECT_EQ(future_result.status, ModeTargetValidity::FUTURE_TIMESTAMP);
}

TEST_F(AutopilotFlightDirectorTest, HoldRecapturesMeasurementsAndPreservesExplicitZero) {
    RecordProperty("requirements", "FR-AFDM-01 FR-AFDM-03 IR-AFDM-06 SR-AFDM-06");
    auto state = createValidAircraftState();
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp -= std::chrono::milliseconds(20);
    state.oldest_contributing_sample = state.timestamp;
    state.vertical_speed = 300.0;
    ASSERT_EQ(flight_director->processInputs(state, {}), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_DOUBLE_EQ(flight_director->getCurrentState().target_altitude, state.altitude);
    ASSERT_EQ(flight_director->disengageAll(), StatusCode::OK);

    state.altitude += 0.1;
    state.timestamp += std::chrono::milliseconds(20);
    state.oldest_contributing_sample = state.timestamp;
    ASSERT_EQ(flight_director->processInputs(state, {}), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto captured = flight_director->getModeTargetInfo(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(captured.source, ModeTargetSource::AIRCRAFT_STATE);
    EXPECT_EQ(captured.timestamp, state.timestamp);
    EXPECT_DOUBLE_EQ(captured.value, state.altitude);
    ASSERT_EQ(flight_director->disengageAll(), StatusCode::OK);

    ASSERT_EQ(flight_director->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 0.0),
              StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto selected = flight_director->getCurrentState();
    EXPECT_TRUE(selected.altitude_target_available);
    EXPECT_DOUBLE_EQ(selected.target_altitude, 0.0);
}

TEST_F(AutopilotFlightDirectorTest, AcceptedModeTargetRetainsValidatedMetadata) {
    const auto timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(
        flight_director->setModeTarget(
            AutopilotMode::HEADING_HOLD,
            180.0,
            ModeTargetSource::FMS,
            timestamp),
        StatusCode::OK);

    const ModeTarget target = flight_director->getModeTargetInfo(
        AutopilotMode::HEADING_HOLD);
    EXPECT_TRUE(target.valid);
    EXPECT_EQ(target.source, ModeTargetSource::FMS);
    EXPECT_EQ(target.timestamp, timestamp);
    EXPECT_GT(target.sequence_number, 0U);

    const ModeTargetValidation validation =
        flight_director->getModeTargetValidation(AutopilotMode::HEADING_HOLD);
    EXPECT_TRUE(validation.valid);
    EXPECT_EQ(validation.status, ModeTargetValidity::VALID);
}

TEST_F(AutopilotFlightDirectorTest, ApproachUsesSelectedHeadingAndSpeed) {
    AircraftState state = createValidAircraftState();
    state.altitude = 1000.0;
    state.heading = 90.0;
    state.attitude.yaw = 90.0;
    state.airspeed = 130.0;
    state.airspeed_reference = 145.0;
    state.flight_phase = FlightPhase::APPROACH;
    state.nav_valid = true;
    state.approach_captured = true;
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, state, createNeutralPilotInputs()),
        StatusCode::OK);

    ASSERT_EQ(flight_director->setModeTarget(AutopilotMode::APPROACH, 500.0),
              StatusCode::OK);
    ASSERT_EQ(flight_director->setModeTarget(AutopilotMode::HEADING_HOLD, 180.0),
              StatusCode::OK);
    ASSERT_EQ(flight_director->setModeTarget(AutopilotMode::SPEED, 150.0),
              StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    const ControlCommands commands =
        flight_director->generateControlCommands(state, createNeutralPilotInputs());

    EXPECT_TRUE(commands.valid);
    EXPECT_DOUBLE_EQ(commands.bank_angle_command, 25.0);
    EXPECT_DOUBLE_EQ(commands.speed_change_command, 1.0);
}

TEST_F(AutopilotFlightDirectorTest, ApproachUsesAircraftReferenceSpeedAndCurrentHeading) {
    AircraftState state = createValidAircraftState();
    state.altitude = 1000.0;
    state.heading = 210.0;
    state.attitude.yaw = 210.0;
    state.airspeed = 150.0;
    state.airspeed_reference = 145.0;
    state.flight_phase = FlightPhase::APPROACH;
    state.nav_valid = true;
    state.approach_captured = true;
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, state, createNeutralPilotInputs()),
        StatusCode::OK);

    ASSERT_EQ(flight_director->setModeTarget(AutopilotMode::APPROACH, 500.0),
              StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    const ControlCommands commands =
        flight_director->generateControlCommands(state, createNeutralPilotInputs());

    EXPECT_TRUE(commands.valid);
    EXPECT_DOUBLE_EQ(commands.bank_angle_command, 0.0);
    EXPECT_DOUBLE_EQ(commands.speed_change_command, -0.25);
}

// Test pilot override
TEST_F(AutopilotFlightDirectorTest, PilotOverride) {
    AircraftState state = createValidAircraftState();
    OverrideDetectionConfig detection_config;
    detection_config.detection_timeout = std::chrono::milliseconds(100);
    detection_config.hysteresis_time = std::chrono::milliseconds(20);
    detection_config.enable_predictive_detection = false;
    OverrideTransitionConfig transition_config;
    transition_config.fade_out_duration = std::chrono::milliseconds(20);
    transition_config.min_manual_time = std::chrono::milliseconds(20);
    ASSERT_EQ(flight_director->configureOverrideHandling(
                  detection_config, transition_config), StatusCode::OK);
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, state, createNeutralPilotInputs()),
        StatusCode::OK);
    // Engage a mode
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Simulate pilot override
    EXPECT_EQ(submitCurrentAircraftState(
                  *flight_director, state, createOverridePilotInputs()), StatusCode::OK);
    
    // Mode should now be NONE
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_TRUE(flight_director->isPilotOverrideActive());

    EXPECT_EQ(flight_director->processPilotOverride(true), StatusCode::OK);
    EXPECT_EQ(flight_director->processPilotOverride(true), StatusCode::OK);
    EXPECT_EQ(flight_director->processPilotOverride(false), StatusCode::OK);
    EXPECT_TRUE(flight_director->isPilotOverrideActive());

    EXPECT_NE(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_NE(flight_director->selectMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_TRUE(flight_director->isPilotOverrideActive());

    EXPECT_EQ(flight_director->requestModeEngagement(AutopilotMode::ALTITUDE_HOLD),
              StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(flight_director->processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(submitCurrentAircraftState(
                  *flight_director, state, createOverridePilotInputs()), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_TRUE(flight_director->isPilotOverrideActive());

    const ControlCommands released_inputs = createNeutralPilotInputs();
    for (int sample = 0; sample < 3; ++sample) {
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        EXPECT_EQ(submitCurrentAircraftState(
                      *flight_director, state, released_inputs), StatusCode::OK);
        EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
        EXPECT_TRUE(flight_director->isPilotOverrideActive());
    }

    EXPECT_NE(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_NE(flight_director->selectMode(AutopilotMode::APPROACH), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_TRUE(flight_director->isPilotOverrideActive());

    EXPECT_EQ(flight_director->selectMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(flight_director->isPilotOverrideActive());
}

TEST_F(AutopilotFlightDirectorTest, ExplicitModeReversionUpdatesActiveMode) {
    AircraftState state = createValidAircraftState();
    state.nav_valid = true;
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, state, createNeutralPilotInputs()),
        StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::LNAV), StatusCode::OK);

    const std::map<SystemFailureType, FailureSeverity> failures{
        {SystemFailureType::FMS_FAILURE, FailureSeverity::MAJOR}
    };

    EXPECT_EQ(flight_director->checkModeReversion(state, failures), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::HEADING_HOLD);

    const auto history = flight_director->getModeReversionHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history[0].from_mode, AutopilotMode::LNAV);
    EXPECT_EQ(history[0].to_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_TRUE(history[0].successful);
    EXPECT_DOUBLE_EQ(history[0].state_at_reversion.airspeed, state.airspeed);
}

TEST_F(AutopilotFlightDirectorTest, SensorFailureReversionUsesAcceptedLowAltitudeState) {
    RecordProperty("requirements", "SR-AFDM-06");
    AircraftState state = createValidAircraftState();
    state.altitude = 500.0;
    state.radar_altitude = 500.0;
    state.flight_phase = FlightPhase::APPROACH;
    state.nav_valid = true;
    state.approach_captured = true;
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, state, createNeutralPilotInputs()),
        StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    AircraftState caller_state = state;
    caller_state.altitude = 5000.0;
    const std::map<SystemFailureType, FailureSeverity> failures{
        {SystemFailureType::SENSOR_FAILURE, FailureSeverity::HAZARDOUS}
    };
    EXPECT_EQ(flight_director->checkModeReversion(caller_state, failures),
              StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::GO_AROUND);

    const auto history = flight_director->getModeReversionHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history[0].failure_type, SystemFailureType::SENSOR_FAILURE);
    EXPECT_EQ(history[0].to_mode, AutopilotMode::GO_AROUND);
    EXPECT_TRUE(history[0].successful);
    EXPECT_DOUBLE_EQ(history[0].state_at_reversion.altitude, 500.0);
}

TEST_F(AutopilotFlightDirectorTest, HandoverRejectsInvalidAttitudeWithoutUsingItAsFeedback) {
    AircraftState valid_state = createValidAircraftState();
    valid_state.sensor_validity_flags = 0xFFFFU;
    valid_state.attitude = Attitude{2.0, 1.0, 45.0};

    ASSERT_EQ(
        flight_director->processInputs(valid_state, createNeutralPilotInputs()),
        StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    const ControlLawHandoverState before_invalid_input =
        flight_director->getHandoverState();

    AircraftState invalid_state = valid_state;
    invalid_state.timestamp = std::chrono::steady_clock::now();
    invalid_state.attitude.yaw = 361.0;
    EXPECT_NE(flight_director->processInputs(invalid_state, createNeutralPilotInputs()),
              StatusCode::OK);

    const ControlLawHandoverState after_invalid_input =
        flight_director->getHandoverState();
    EXPECT_FALSE(after_invalid_input.handover_in_progress);
    EXPECT_FALSE(after_invalid_input.validation_passed);
    EXPECT_DOUBLE_EQ(
        after_invalid_input.current_attitude.yaw,
        before_invalid_input.current_attitude.yaw);
    EXPECT_LE(after_invalid_input.max_yaw_deviation, 5.0);
}

TEST_F(AutopilotFlightDirectorTest, HandoverAcceptsEquivalentCompassAndSignedYaw) {
    RecordProperty("requirements", "FR-AFDM-05 PR-AFDM-02 VR-AFDM-02");
    auto state = createValidAircraftState();
    state.attitude.yaw = state.heading = 275.0;
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    state.attitude.yaw = -85.0;
    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    EXPECT_TRUE(flight_director->getHandoverState().handover_in_progress);
    EXPECT_DOUBLE_EQ(flight_director->getHandoverState().max_yaw_deviation, 0.0);
}

TEST_F(AutopilotFlightDirectorTest, StableHandoverClosesOnceAndKeepsHeadingHold) {
    RecordProperty("requirements", "FR-AFDM-03 FR-AFDM-05 PR-AFDM-02 VR-AFDM-02 FR-FCC-05");
    auto state = createValidAircraftState();
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_TRUE(flight_director->getCurrentState().mode_transition_in_progress);

    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i <= 155; ++i) {
        std::this_thread::sleep_until(start + std::chrono::milliseconds(i * 20));
        state.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
        flight_director->generateControlCommands(state, pilot);
        ASSERT_EQ(flight_director->getActiveMode(), AutopilotMode::HEADING_HOLD);
    }

    const auto handover = flight_director->getHandoverState();
    EXPECT_FALSE(handover.handover_in_progress);
    EXPECT_TRUE(handover.validation_passed);
    EXPECT_GE(handover.handover_duration.count(), 2000);
    EXPECT_LE(handover.handover_duration.count(), 3000);
    EXPECT_FALSE(flight_director->getCurrentState().mode_transition_in_progress);
    const auto metrics = flight_director->getHandoverValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, 1U);
    EXPECT_EQ(metrics.successful_handovers, 1U);
}

TEST_F(AutopilotFlightDirectorTest, UnfinishedHandoverStillTimesOut) {
    RecordProperty("requirements", "FR-AFDM-08 VR-AFDM-01 VR-AFDM-02");
    HandoverValidationConfig limits;
    limits.max_handover_duration = std::chrono::milliseconds(30);
    ASSERT_EQ(flight_director->configureHandoverValidation(limits), StatusCode::OK);
    auto state = createValidAircraftState();
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(45));
    state.timestamp = std::chrono::steady_clock::now();
    EXPECT_EQ(flight_director->processInputs(state, pilot), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(flight_director->getHandoverState().validation_passed);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
}

TEST_F(AutopilotFlightDirectorTest, UnfinishedHandoverTimesOutWithoutFurtherFeedback) {
    HandoverValidationConfig limits;
    limits.max_handover_duration = std::chrono::milliseconds(30);
    ASSERT_EQ(flight_director->configureHandoverValidation(limits), StatusCode::OK);
    auto state = createValidAircraftState();
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_TRUE(flight_director->getHandoverState().handover_in_progress);

    std::this_thread::sleep_for(std::chrono::milliseconds(45));
    EXPECT_EQ(flight_director->processTimingEnforcement(), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(flight_director->getHandoverState().validation_passed);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
    const auto metrics = flight_director->getHandoverValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, 1U);
    EXPECT_EQ(metrics.failed_handovers, 1U);
    EXPECT_EQ(metrics.successful_handovers, 0U);
}

TEST_F(AutopilotFlightDirectorTest, HandoverTimeoutUsesHardDirectorLimit) {
    HandoverValidationConfig limits;
    limits.max_handover_duration = std::chrono::milliseconds(5000);
    ASSERT_EQ(flight_director->configureHandoverValidation(limits), StatusCode::OK);
    auto state = createValidAircraftState();
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    const auto start = flight_director->getHandoverState().handover_start_time;

    std::this_thread::sleep_until(start + TimingConstraints::HANDOVER_TIMEOUT +
                                  std::chrono::milliseconds(20));
    // The deadline expired without a current observation for rollback.
    EXPECT_EQ(flight_director->processTimingEnforcement(), StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_FALSE(flight_director->getHandoverState().validation_passed);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
    const auto metrics = flight_director->getHandoverValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, 1U);
    EXPECT_EQ(metrics.failed_handovers, 1U);
    EXPECT_EQ(metrics.successful_handovers, 0U);
}

TEST_F(AutopilotFlightDirectorTest, DisengageCancelsPendingHandover) {
    HandoverValidationConfig limits;
    limits.max_handover_duration = std::chrono::milliseconds(20);
    ASSERT_EQ(flight_director->configureHandoverValidation(limits), StatusCode::OK);

    AircraftState state = createValidAircraftState();
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_TRUE(flight_director->getHandoverState().handover_in_progress);
    ASSERT_TRUE(flight_director->getCurrentState().mode_transition_in_progress);

    ASSERT_EQ(flight_director->disengageAll(), StatusCode::OK);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
    EXPECT_FALSE(flight_director->getHandoverState().validation_passed);
    EXPECT_FALSE(flight_director->getCurrentState().mode_transition_in_progress);
    const auto metrics = flight_director->getHandoverValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, 1U);
    EXPECT_EQ(metrics.failed_handovers, 1U);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    state.timestamp = std::chrono::steady_clock::now();
    EXPECT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
}

TEST_F(AutopilotFlightDirectorTest, SupersedingModeRequestClosesOldHandoverBeforeStartingNewOne) {
    auto state = createValidAircraftState();
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_TRUE(flight_director->getHandoverState().handover_in_progress);

    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto handover = flight_director->getHandoverState();
    EXPECT_TRUE(handover.handover_in_progress);
    EXPECT_EQ(handover.from_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(handover.to_mode, AutopilotMode::ALTITUDE_HOLD);
    const auto metrics = flight_director->getHandoverValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, 1U);
    EXPECT_EQ(metrics.failed_handovers, 1U);
}

TEST_F(AutopilotFlightDirectorTest, ExplicitCompletionCannotCloseAnActiveModeHandover) {
    auto state = createValidAircraftState();
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    EXPECT_EQ(flight_director->completeHandoverValidation(), StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::HEADING_HOLD);
    EXPECT_TRUE(flight_director->getHandoverState().handover_in_progress);
    EXPECT_EQ(flight_director->getHandoverValidationMetrics().total_handovers, 0U);

    ASSERT_EQ(flight_director->processPilotOverride(true), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
    const auto metrics = flight_director->getHandoverValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, 1U);
    EXPECT_EQ(metrics.failed_handovers, 1U);
}

TEST_F(AutopilotFlightDirectorTest, StandaloneHandoverFailureDoesNotRejectMatchingActiveMode) {
    auto state = createValidAircraftState();
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->startHandoverValidation(
                  AutopilotMode::HEADING_HOLD,
                  AutopilotMode::ALTITUDE_HOLD,
                  state.attitude),
              StatusCode::OK);

    state.attitude.pitch += 6.0;
    EXPECT_NE(flight_director->validateControlLawHandover(
                  AutopilotMode::HEADING_HOLD,
                  AutopilotMode::ALTITUDE_HOLD,
                  state),
              StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    const auto handover = flight_director->getHandoverState();
    EXPECT_FALSE(handover.handover_in_progress);
    EXPECT_FALSE(handover.validation_passed);
    const auto metrics = flight_director->getHandoverValidationMetrics();
    EXPECT_EQ(metrics.total_handovers, 1U);
    EXPECT_EQ(metrics.failed_handovers, 1U);
}

TEST_F(AutopilotFlightDirectorTest, HandoverRestoresPriorModeOnBlendRateViolation) {
    RecordProperty("requirements", "FR-AFDM-05 FR-AFDM-08 PR-AFDM-02 VR-AFDM-02");
    auto state = createValidAircraftState();
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    flight_director->generateControlCommands(state, pilot);

    // This rate exceeds the blend limit while staying within the attitude monitor limit.
    std::this_thread::sleep_for(TimingConstraints::FLIGHT_DIRECTOR_PERIOD);
    state.timestamp = std::chrono::steady_clock::now();
    state.attitude.pitch += 0.6;
    state.pitch_rate = 6.0;
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    EXPECT_FALSE(flight_director->generateControlCommands(state, pilot).valid);
    EXPECT_FALSE(flight_director->getFlightDirectorCueSnapshot().fresh);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
    std::this_thread::sleep_for(TimingConstraints::PILOT_INPUT_PERIOD);
    state.timestamp = std::chrono::steady_clock::now();
    state.pitch_rate = 0.0;
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    EXPECT_TRUE(flight_director->generateControlCommands(state, pilot).valid);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
    EXPECT_FALSE(flight_director->getHandoverState().validation_passed);
    EXPECT_EQ(flight_director->getHandoverValidationMetrics().successful_handovers, 0U);
}

TEST_F(AutopilotFlightDirectorTest, ScheduledFeedbackRejectsPitchAndRollBeforeTheNextGuidanceTick) {
    RecordProperty("requirements", "FR-AFDM-05 FR-AFDM-07 PR-AFDM-02 VR-AFDM-02");
    auto state = createValidAircraftState();
    ASSERT_EQ(flight_director->updateScheduledInputSnapshot(state, createNeutralPilotInputs()),
              StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    const auto previous = state.timestamp;
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    state.timestamp = std::chrono::steady_clock::now();
    const double interval = std::chrono::duration<double>(state.timestamp - previous).count();
    state.attitude.pitch -= 5.1;
    state.attitude.roll += 5.1;
    state.pitch_rate = -5.1 / interval;
    state.roll_rate = 5.1 / interval;
    EXPECT_NE(flight_director->updateScheduledAircraftState(state), StatusCode::OK);
    EXPECT_TRUE(flight_director->areSensorInputsValid());
    const auto rejected = flight_director->getHandoverState();
    EXPECT_FALSE(rejected.handover_in_progress);
    EXPECT_FALSE(rejected.validation_passed);
    EXPECT_NEAR(rejected.max_pitch_deviation, 5.1, 1e-9);
    EXPECT_NEAR(rejected.max_roll_deviation, 5.1, 1e-9);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(flight_director->getFlightDirectorCueSnapshot().fresh);
}

TEST_F(AutopilotFlightDirectorTest, StaleScheduledFeedbackCannotResumeAnInterruptedHandover) {
    RecordProperty("requirements", "FR-AFDM-05 FR-AFDM-07 VR-AFDM-02");
    auto state = createValidAircraftState();
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_TRUE(flight_director->generateControlCommands(state, pilot).valid);

    state.timestamp -= std::chrono::seconds(1);
    EXPECT_NE(flight_director->updateScheduledAircraftState(state), StatusCode::OK);
    EXPECT_FALSE(flight_director->getFlightDirectorCueSnapshot().fresh);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
    EXPECT_FALSE(flight_director->getHandoverState().validation_passed);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);

    state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(flight_director->updateScheduledAircraftState(state), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_EQ(flight_director->getHandoverValidationMetrics().failed_handovers, 1U);
}

TEST_F(AutopilotFlightDirectorTest, CommandGenerationRejectsExcursionWithoutAnotherInputCycle) {
    RecordProperty("requirements", "FR-AFDM-05 FR-AFDM-07 PR-AFDM-02 VR-AFDM-02");
    auto state = createValidAircraftState();
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    const auto start = flight_director->getHandoverState().handover_start_time;
    ASSERT_TRUE(flight_director->generateControlCommands(state, pilot).valid);
    ASSERT_TRUE(flight_director->getFlightDirectorCueSnapshot().fresh);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getHandoverState().handover_start_time, start);
    EXPECT_EQ(flight_director->getHandoverTelemetry().size(), 1U);

    state.timestamp = std::chrono::steady_clock::now();
    state.attitude.roll -= 5.01;
    EXPECT_FALSE(flight_director->generateControlCommands(state, pilot).valid);
    EXPECT_FALSE(flight_director->getFlightDirectorCueSnapshot().fresh);
    const auto rejected = flight_director->getHandoverState();
    EXPECT_FALSE(rejected.handover_in_progress);
    EXPECT_FALSE(rejected.validation_passed);
    EXPECT_NEAR(rejected.max_roll_deviation, 5.01, 1e-9);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(flight_director->getHandoverValidationMetrics().failed_handovers, 1U);
}

TEST_F(AutopilotFlightDirectorTest, ApproachHandoverIncludesFinalFeedbackBeforeTimeout) {
    RecordProperty("requirements", "FR-FCC-04 FR-AFDM-05 PR-AFDM-02 VR-AFDM-02");
    auto state = createValidAircraftState();
    state.altitude = state.radio_altitude = state.radar_altitude = 2500.0;
    state.airspeed = state.ground_speed = 140.0;
    state.flight_phase = FlightPhase::DESCENT;
    state.gear_down = true;
    state.flap_position_deg = 20.0;
    state.vertical_speed = -500.0;
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    state.flight_phase = FlightPhase::APPROACH;
    state.nav_valid = true;
    state.approach_captured = true;
    ASSERT_EQ(submitCurrentAircraftState(*flight_director, state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i <= 62; ++i) {
        std::this_thread::sleep_until(start + i * TimingConstraints::PILOT_INPUT_PERIOD);
        const auto previous_time = state.timestamp;
        state.timestamp = std::chrono::steady_clock::now();
        const auto elapsed = std::chrono::duration<double>(state.timestamp - start).count();
        state.altitude = state.radio_altitude = state.radar_altitude =
            2500.0 + state.vertical_speed * elapsed / 60.0;
        state.airspeed = state.ground_speed = 140.0 - elapsed;
        state.pitch_rate = 0.0;
        if (i == 2) {
            constexpr double pitch_change = 0.12;
            const double interval = std::chrono::duration<double>(state.timestamp - previous_time).count();
            ASSERT_GT(interval, 0.0);
            state.attitude.pitch += pitch_change;
            state.pitch_rate = pitch_change / interval;
        }
        ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK)
            << "Sample " << i << ", pitch " << state.attitude.pitch
            << ", pitch rate " << state.pitch_rate << ", elapsed time " << elapsed;
        if (i % 2 == 0) {
            flight_director->generateControlCommands(state, pilot);
        }
        ASSERT_EQ(flight_director->getActiveMode(), AutopilotMode::APPROACH);
    }
    const auto result = flight_director->getHandoverState();
    EXPECT_TRUE(result.validation_passed);
    EXPECT_FALSE(result.handover_in_progress);
    EXPECT_LE(result.handover_duration, TimingConstraints::HANDOVER_TIMEOUT);
    EXPECT_NEAR(result.max_pitch_deviation, 0.12, 1e-6);
    EXPECT_FALSE(flight_director->getCurrentState().mode_transition_in_progress);
}

TEST_F(AutopilotFlightDirectorTest, FailedHandoverValidationRejectsTransition) {
    AircraftState state = createValidAircraftState();
    state.attitude = Attitude{2.0, 1.0, 45.0};

    ASSERT_EQ(
        flight_director->processInputs(state, createNeutralPilotInputs()),
        StatusCode::OK);
    ASSERT_EQ(
        flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::OK);
    ASSERT_EQ(
        flight_director->engageMode(AutopilotMode::HEADING_HOLD),
        StatusCode::OK);

    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    state.timestamp = std::chrono::steady_clock::now();
    state.attitude.pitch += 6.0;
    state.pitch_rate = 24.0;
    const StatusCode result =
        flight_director->processInputs(state, createNeutralPilotInputs());

    EXPECT_NE(result, StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);

    const ControlLawHandoverState handover_state =
        flight_director->getHandoverState();
    EXPECT_FALSE(handover_state.handover_in_progress);
    EXPECT_FALSE(handover_state.validation_passed);
    EXPECT_GT(handover_state.max_pitch_deviation, 5.0);
    EXPECT_DOUBLE_EQ(handover_state.current_attitude.pitch, 2.0);

    bool altitude_hold_active = false;
    bool heading_hold_active = false;
    for (const auto& annunciation : flight_director->getModeAnnunciations()) {
        if (annunciation.mode == AutopilotMode::ALTITUDE_HOLD) {
            altitude_hold_active = annunciation.active;
        }
        if (annunciation.mode == AutopilotMode::HEADING_HOLD) {
            heading_hold_active = annunciation.active;
        }
    }
    EXPECT_TRUE(altitude_hold_active);
    EXPECT_FALSE(heading_hold_active);
}

TEST_F(AutopilotFlightDirectorTest, FailedApproachHandoverRestoresPriorModeWhenCaptureRemainsValid) {
    auto state = createValidAircraftState();
    state.altitude = state.radio_altitude = state.radar_altitude = 2500.0;
    state.airspeed = state.ground_speed = 150.0;
    state.vertical_speed = -500.0;
    state.flight_phase = FlightPhase::APPROACH;
    state.gear_down = true;
    state.flap_position_deg = 20.0;
    state.nav_valid = true;
    state.approach_captured = true;
    const auto pilot = createNeutralPilotInputs();

    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH_LNAV), StatusCode::OK);

    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    state.timestamp = std::chrono::steady_clock::now();
    state.attitude.pitch += 6.0;
    state.pitch_rate = 24.0;
    EXPECT_NE(flight_director->processInputs(state, pilot), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::APPROACH);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
    EXPECT_FALSE(flight_director->getHandoverState().validation_passed);
}

TEST_F(AutopilotFlightDirectorTest, StandaloneHandoverFailureCannotEngageAnIdleDirector) {
    RecordProperty("requirements", "FR-AFDM-01 FR-AFDM-05 SR-AFDM-06");
    auto state = createValidAircraftState();
    ASSERT_EQ(flight_director->startHandoverValidation(
                  AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD, state.attitude),
              StatusCode::OK);
    state.attitude.pitch += 6.0;
    EXPECT_NE(flight_director->validateControlLawHandover(
                  AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD, state),
              StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
}

TEST_F(AutopilotFlightDirectorTest, PublicHandoverValidationFailureRejectsTransition) {
    AircraftState state = createValidAircraftState();
    state.attitude = Attitude{2.0, 1.0, 45.0};

    ASSERT_EQ(
        flight_director->processInputs(state, createNeutralPilotInputs()),
        StatusCode::OK);
    ASSERT_EQ(
        flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::OK);
    ASSERT_EQ(
        flight_director->engageMode(AutopilotMode::HEADING_HOLD),
        StatusCode::OK);

    state.attitude.pitch += 6.0;
    const StatusCode result = flight_director->validateControlLawHandover(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        state);

    EXPECT_NE(result, StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
    EXPECT_FALSE(flight_director->getHandoverState().validation_passed);
}

TEST_F(AutopilotFlightDirectorTest, FailedPendingHandoverValidationRejectsTransition) {
    RecordProperty("requirements", "FR-AFDM-05 PR-AFDM-02 SR-AFDM-06");
    AircraftState state = createValidAircraftState();
    state.attitude = Attitude{2.0, 1.0, 45.0};

    ASSERT_EQ(
        flight_director->processInputs(state, createNeutralPilotInputs()),
        StatusCode::OK);
    ASSERT_EQ(
        flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD),
        StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(75));
    ASSERT_EQ(
        flight_director->requestModeEngagement(AutopilotMode::HEADING_HOLD),
        StatusCode::OK);
    ASSERT_EQ(flight_director->processTimingEnforcement(), StatusCode::OK);
    ASSERT_TRUE(flight_director->getHandoverState().handover_in_progress);

    // Keep the sensor observation consistent while exceeding the handover limit.
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    const auto previous_time = state.timestamp;
    state.timestamp = std::chrono::steady_clock::now();
    state.attitude.pitch += 6.0;
    state.pitch_rate = 6.0 / std::chrono::duration<double>(state.timestamp - previous_time).count();
    const StatusCode result =
        flight_director->processInputs(state, createNeutralPilotInputs());

    EXPECT_NE(result, StatusCode::OK);
    EXPECT_TRUE(flight_director->areSensorInputsValid());
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
}

TEST_F(AutopilotFlightDirectorTest, SensorFailureIsRejectedBeforePhaseProcessing) {
    ASSERT_EQ(
        requestPhaseTransitionWithObservedState(
            *flight_director, FlightPhase::TAKEOFF_ROLL),
        StatusCode::OK);

    Logger::getInstance().initialize(LogLevel::DEBUG, LogLevel::DEBUG);

    AircraftState state = createValidAircraftState();
    state.altitude = 10000.0;
    state.airspeed = 700.0;

    ASSERT_EQ(
        flight_director->processInputs(state, createNeutralPilotInputs()),
        StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(flight_director->getCurrentFlightPhase(), FlightPhase::TAKEOFF_ROLL);

    const auto logs = Logger::getInstance().getRecentLogs();
    const auto failure_log = std::find_if(
        logs.begin(),
        logs.end(),
        [](const LogMessage& log) {
            return log.source == Subsystem::AUTOPILOT_DIRECTOR &&
                   log.level == LogLevel::WARNING &&
                   log.message.find("Sensor input validation failed") != std::string::npos;
    });
    EXPECT_NE(failure_log, logs.end());
}

TEST_F(AutopilotFlightDirectorTest, DescentNearSpeedLimitCanRevertToAltitudeHold) {
    RecordProperty("requirements", "FR-AFDM-08 SR-AFDM-06");
    auto state = createValidAircraftState();
    state.flight_phase = FlightPhase::DESCENT;
    state.vmo = state.airspeed + 5.0;
    ASSERT_EQ(submitCurrentAircraftState(*flight_director, state), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::DESCENT), StatusCode::OK);

    ASSERT_EQ(submitCurrentAircraftState(*flight_director, state), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    const auto history = flight_director->getModeReversionHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history[0].failure_type, SystemFailureType::ENVELOPE_VIOLATION);
    EXPECT_EQ(history[0].to_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_TRUE(history[0].successful);
}

TEST_F(AutopilotFlightDirectorTest, EnvelopeReversionCannotBypassAltitudeHoldPreconditions) {
    RecordProperty("requirements", "SR-AFDM-06");
    AircraftState state = createValidAircraftState();
    state.flight_phase = FlightPhase::CLIMB;
    state.altitude = 5000.0;
    state.airspeed = 180.0;
    state.attitude.pitch = 20.0;
    state.vertical_speed = 4500.0;
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, state, createNeutralPilotInputs()),
        StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::CLIMB), StatusCode::OK);

    std::this_thread::sleep_for(std::chrono::seconds(1));
    state.timestamp = std::chrono::steady_clock::now();
    state.altitude = 5075.0;
    state.attitude.pitch = 28.0;
    state.pitch_rate = 8.0;
    state.vertical_speed = 4500.0;

    EXPECT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()),
              StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);

    const auto history = flight_director->getModeReversionHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history[0].failure_type, SystemFailureType::ENVELOPE_VIOLATION);
    EXPECT_EQ(history[0].to_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(history[0].successful);
}

TEST_F(AutopilotFlightDirectorTest, ControlSurfaceReversionDisconnectsAutopilot) {
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, createValidAircraftState(), createNeutralPilotInputs()),
        StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);

    const AircraftState state = createValidAircraftState();
    const std::map<SystemFailureType, FailureSeverity> failures{
        {SystemFailureType::CONTROL_SURFACE_FAILURE, FailureSeverity::HAZARDOUS}
    };

    EXPECT_EQ(flight_director->checkModeReversion(state, failures), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);

    const auto history = flight_director->getModeReversionHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history[0].to_mode, AutopilotMode::NONE);
    EXPECT_TRUE(history[0].successful);
}

// Test mode annunciations timing
TEST_F(AutopilotFlightDirectorTest, ModeAnnunciationTiming) {
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, createValidAircraftState(), createNeutralPilotInputs()),
        StatusCode::OK);
    // Record the time before engagement
    auto start_time = std::chrono::steady_clock::now();
    
    // Engage a mode
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Get annunciations
    auto annunciations = flight_director->getModeAnnunciations();
    EXPECT_EQ(annunciations.size(), 1);
    
    if (annunciations.size() > 0) {
        EXPECT_EQ(annunciations[0].mode, AutopilotMode::ALTITUDE_HOLD);
        EXPECT_TRUE(annunciations[0].active);
        
        // Activation time should be after the start time
        EXPECT_GT(annunciations[0].activation_time, start_time);
    }
    
    // Disengage and check deactivation time
    EXPECT_EQ(flight_director->disengageAll(), StatusCode::OK);
    
    // Get annunciations again, should be empty now
    annunciations = flight_director->getModeAnnunciations();
    EXPECT_TRUE(annunciations.empty());
}

// Test disengaging all modes
TEST_F(AutopilotFlightDirectorTest, DisengageAll) {
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, createValidAircraftState(), createNeutralPilotInputs()),
        StatusCode::OK);
    // First, arm and engage multiple modes
    EXPECT_EQ(flight_director->armMode(AutopilotMode::APPROACH), StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Verify modes are armed/active
    EXPECT_TRUE(flight_director->isModeArmed(AutopilotMode::APPROACH));
    EXPECT_TRUE(flight_director->isModeActive(AutopilotMode::ALTITUDE_HOLD));
    
    // Disengage all
    EXPECT_EQ(flight_director->disengageAll(), StatusCode::OK);
    
    // Verify all modes are disengaged and disarmed
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    EXPECT_FALSE(flight_director->isModeArmed(AutopilotMode::APPROACH));
    EXPECT_FALSE(flight_director->isModeActive(AutopilotMode::ALTITUDE_HOLD));
    
    // All annunciations should be cleared
    auto annunciations = flight_director->getModeAnnunciations();
    EXPECT_TRUE(annunciations.empty());
}

// Test mode annunciation timing requirements
TEST_F(AutopilotFlightDirectorTest, ModeAnnunciationTimingRequirements) {
    ASSERT_EQ(
        submitCurrentAircraftState(
            *flight_director, createValidAircraftState(), createNeutralPilotInputs()),
        StatusCode::OK);
    // Specification requires mode annunciations to update within 0.5 seconds
    
    // Record time before engagement
    auto start_time = std::chrono::steady_clock::now();
    
    // Engage a mode
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Get annunciations
    auto annunciations = flight_director->getModeAnnunciations();
    EXPECT_FALSE(annunciations.empty());
    
    if (!annunciations.empty()) {
        // Calculate the time it took for activation
        auto activation_time = annunciations[0].activation_time;
        auto time_diff = std::chrono::duration_cast<std::chrono::milliseconds>(
            activation_time - start_time).count();
        
        // Time difference should be under 500ms (0.5 seconds)
        EXPECT_LT(time_diff, 500) << "Mode activation time exceeds 0.5 second requirement";
    }
}

} // namespace test
} // namespace ap

// Main function to run the tests
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
