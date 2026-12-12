#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include "ap_types.h"
#include "logger.h"
#include "smooth_control_law_handover_validator.h"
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
        // Create aircraft configuration
        AircraftConfiguration config;
        config.name = "Test Aircraft";
        config.max_altitude = 45000.0;
        config.envelope_limits.max_speed_knots = {350.0, 365.0};
        config.stall_params.base_stall_speed_kts = 65.0;

        // Create flight director
        flight_director = std::make_unique<AutopilotFlightDirector>(config);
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
    static AircraftState createValidAircraftState() {
        AircraftState state;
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
    const AircraftState state = createValidAircraftState();
    const ControlCommands pilot_input = createNeutralPilotInputs();

    EXPECT_EQ(
        flight_director->updateScheduledInputSnapshot(state, pilot_input),
        StatusCode::OK);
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
    // Try to engage valid modes
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Disengage and try another mode
    EXPECT_EQ(flight_director->disengageAll(), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::HEADING_HOLD);
}

TEST_F(AutopilotFlightDirectorTest, DirectEngagementUsesNominalStateBeforeSensorSample) {
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);

    const auto metrics = flight_director->getTimingMetrics();
    ASSERT_TRUE(metrics.find("mode_engagement_state_fabricated") != metrics.end());
    EXPECT_EQ(metrics.at("mode_engagement_state_fabricated"), 1.0);
}

TEST_F(AutopilotFlightDirectorTest, InterlockReceivesConstructedStateBeforeSensorSample) {
    AircraftState observed_state;
    bool state_observed = false;

    ModePrecondition state_observer{};
    state_observer.type = PreconditionType::SENSOR_VALIDITY;
    state_observer.required = true;
    state_observer.description = "Observe constructed engagement state";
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
    EXPECT_DOUBLE_EQ(observed_state.airspeed, 200.0);
    EXPECT_DOUBLE_EQ(observed_state.altitude, 5000.0);
    EXPECT_TRUE(observed_state.nav_valid);
    EXPECT_EQ(observed_state.sensor_validity_flags, 0xFFFFU);
    EXPECT_EQ(observed_state.flight_phase, FlightPhase::CRUISE);
}

TEST_F(AutopilotFlightDirectorTest, DeferredEngagementUsesNominalStateBeforeSensorSample) {
    EXPECT_EQ(flight_director->requestModeEngagement(AutopilotMode::HEADING_HOLD),
              StatusCode::OK);
    EXPECT_EQ(flight_director->processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::HEADING_HOLD);

    const auto metrics = flight_director->getTimingMetrics();
    ASSERT_TRUE(metrics.find("mode_engagement_state_fabricated") != metrics.end());
    EXPECT_EQ(metrics.at("mode_engagement_state_fabricated"), 1.0);
}

TEST_F(AutopilotFlightDirectorTest, DisengagementIsAvailableOutsideFlightEnvelope) {
    AircraftState state = createValidAircraftState();
    state.attitude.roll = 35.0;

    EXPECT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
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

    EXPECT_EQ(flight_director->engageMode(AutopilotMode::APPROACH),
              StatusCode::OK);
    state = flight_director->getCurrentState();
    EXPECT_EQ(state.current_mode, AutopilotMode::APPROACH);
    EXPECT_EQ(state.lateral_mode, AutopilotMode::APPROACH);
    EXPECT_EQ(state.vertical_mode, AutopilotMode::APPROACH);
}

// Test mode transitions
TEST_F(AutopilotFlightDirectorTest, ModeTransitions) {
    // Valid transitions
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    
    // The flight director allows HEADING_HOLD while ALTITUDE_HOLD is active
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::HEADING_HOLD);
    
    // Try a valid transition to approach
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::APPROACH);
    
    // Try a valid transition to go-around
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::GO_AROUND);
    
    // Reset for invalid transition tests
    EXPECT_EQ(flight_director->disengageAll(), StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    
    // Invalid transitions
    // From APPROACH mode, cannot engage ALTITUDE_HOLD directly
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::APPROACH);
}

// Test automatic mode transitions based on aircraft state
TEST_F(AutopilotFlightDirectorTest, AutomaticModeTransitions) {
    // Set target altitude
    EXPECT_EQ(flight_director->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0), StatusCode::OK);
    
    // Engage climb mode
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::CLIMB), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::CLIMB);
    
    // Process inputs with aircraft below target altitude
    AircraftState state = createValidAircraftState();
    state.altitude = 9500.0;  // Below the target altitude
    state.airspeed = 80.0;
    state.attitude.pitch = 20.0;
    state.vertical_speed = 9000.0;
    EXPECT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    
    // Mode should still be CLIMB since we haven't reached target
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::CLIMB);
    
    // Approach the target using valid one second sensor updates.
    for (int step = 1; step <= 3; ++step) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        state.altitude = 9500.0 + 150.0 * step;
        state.airspeed -= 0.1;
        state.vertical_speed = 9000.0;
        state.attitude.pitch = 20.0;
        state.pitch_rate = 0.0;
        EXPECT_EQ(
            flight_director->processInputs(state, createNeutralPilotInputs()),
            StatusCode::OK);
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));
    state.airspeed -= 0.1;
    state.vertical_speed = 0.0;
    state.pitch_rate = 0.0;
    EXPECT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    
    // Mode should have automatically transitioned to ALTITUDE_HOLD
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Test for DESCENT mode
    EXPECT_EQ(flight_director->disengageAll(), StatusCode::OK);
    EXPECT_EQ(flight_director->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 9000.0), StatusCode::OK);
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::DESCENT), StatusCode::OK);
    
    // Confirm descent remains active before approaching its target.
    EXPECT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    
    // Mode should still be DESCENT
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::DESCENT);
    
    // Descend with valid one second sensor updates.
    for (int step = 1; step <= 7; ++step) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        state.altitude = 9950.0 - 150.0 * step;
        state.airspeed -= 0.1;
        state.vertical_speed = -9000.0;
        state.pitch_rate = 0.0;
        EXPECT_EQ(
            flight_director->processInputs(state, createNeutralPilotInputs()),
            StatusCode::OK);
    }
    
    // Mode should have automatically transitioned to ALTITUDE_HOLD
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
    // Engage a mode
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Simulate pilot override
    AircraftState state = createValidAircraftState();
    EXPECT_EQ(flight_director->processInputs(state, createOverridePilotInputs()), StatusCode::OK);
    
    // Mode should now be NONE
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::NONE);
    
    // Re-engage mode and then stop override
    EXPECT_EQ(flight_director->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Process with neutral inputs
    EXPECT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    
    // Mode should still be ALTITUDE_HOLD
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
}

TEST_F(AutopilotFlightDirectorTest, ExplicitModeReversionUpdatesActiveMode) {
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::LNAV), StatusCode::OK);

    const AircraftState state = createValidAircraftState();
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

TEST_F(AutopilotFlightDirectorTest, SensorReversionRunsDuringInputProcessing) {
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    AircraftState state = createValidAircraftState();
    state.altitude = 500.0;
    state.radar_altitude = 500.0;
    state.flight_phase = FlightPhase::APPROACH;
    state.approach_captured = true;

    ASSERT_EQ(
        flight_director->processInputs(state, createNeutralPilotInputs()),
        StatusCode::OK);

    state.sensor_validity_flags = 0U;

    EXPECT_EQ(
        flight_director->processInputs(state, createNeutralPilotInputs()),
        StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::GO_AROUND);

    const auto history = flight_director->getModeReversionHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history[0].failure_type, SystemFailureType::SENSOR_FAILURE);
    EXPECT_EQ(history[0].to_mode, AutopilotMode::GO_AROUND);
    EXPECT_TRUE(history[0].successful);
}

TEST_F(AutopilotFlightDirectorTest, HandoverUsesStoredAttitudeWhenInputAttitudeIsInvalid) {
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
    invalid_state.attitude.yaw = 200.0;
    ASSERT_EQ(
        flight_director->processInputs(invalid_state, createNeutralPilotInputs()),
        StatusCode::OK);

    const ControlLawHandoverState after_invalid_input =
        flight_director->getHandoverState();
    EXPECT_TRUE(after_invalid_input.handover_in_progress);
    EXPECT_DOUBLE_EQ(
        after_invalid_input.current_attitude.yaw,
        before_invalid_input.current_attitude.yaw);
    EXPECT_LE(after_invalid_input.max_yaw_deviation, 5.0);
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
    flight_director->generateControlCommands(state, pilot);
    std::this_thread::sleep_for(TimingConstraints::PILOT_INPUT_PERIOD);
    state.timestamp = std::chrono::steady_clock::now();
    state.pitch_rate = 0.0;
    EXPECT_EQ(flight_director->processInputs(state, pilot), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
    EXPECT_FALSE(flight_director->getHandoverState().validation_passed);
    EXPECT_EQ(flight_director->getHandoverValidationMetrics().successful_handovers, 0U);
}

TEST_F(AutopilotFlightDirectorTest, ApproachHandoverIncludesFinalFeedbackBeforeTimeout) {
    RecordProperty("requirements", "FR-FCC-04 FR-AFDM-05 PR-AFDM-02 VR-AFDM-02");
    auto state = createValidAircraftState();
    state.altitude = state.radio_altitude = state.radar_altitude = 2500.0;
    state.airspeed = state.ground_speed = 140.0;
    state.flight_phase = FlightPhase::APPROACH;
    state.gear_down = true;
    state.flap_position_deg = 20.0;
    state.vertical_speed = -500.0;
    const auto pilot = createNeutralPilotInputs();
    ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i <= 62; ++i) {
        std::this_thread::sleep_until(start + i * TimingConstraints::PILOT_INPUT_PERIOD);
        state.timestamp = std::chrono::steady_clock::now();
        const auto elapsed = std::chrono::duration<double>(state.timestamp - start).count();
        state.altitude = state.radio_altitude = state.radar_altitude =
            2500.0 + state.vertical_speed * elapsed / 60.0;
        state.airspeed = state.ground_speed = 140.0 - elapsed;
        if (i == 2) {
            state.attitude.pitch += 0.12;
        }
        ASSERT_EQ(flight_director->processInputs(state, pilot), StatusCode::OK);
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

    state.attitude.pitch += 6.0;
    const StatusCode result =
        flight_director->processInputs(state, createNeutralPilotInputs());

    EXPECT_NE(result, StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FALSE(flight_director->getHandoverState().handover_in_progress);
}

TEST_F(AutopilotFlightDirectorTest, SensorFailureIsRejectedBeforePhaseProcessing) {
    ASSERT_EQ(
        flight_director->requestFlightPhaseTransition(FlightPhase::TAKEOFF_ROLL),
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

TEST_F(AutopilotFlightDirectorTest, EnvelopeReversionRunsDuringInputProcessing) {
    ASSERT_EQ(flight_director->engageMode(AutopilotMode::CLIMB), StatusCode::OK);

    AircraftState state = createValidAircraftState();
    state.attitude.pitch = 28.0;
    state.airspeed = 80.0;
    state.vertical_speed = 1000.0;

    EXPECT_EQ(flight_director->processInputs(state, createNeutralPilotInputs()), StatusCode::OK);
    EXPECT_EQ(flight_director->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
}

TEST_F(AutopilotFlightDirectorTest, ControlSurfaceReversionDisconnectsAutopilot) {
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
