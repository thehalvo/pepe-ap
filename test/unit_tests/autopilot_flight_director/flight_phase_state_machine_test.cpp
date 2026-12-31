/**
 * @file flight_phase_state_machine_test.cpp
 * @brief Comprehensive unit tests for flight phase state machine
 * 
 * Tests the complete flight phase state machine implementation
 * to ensure compliance with DO-178C DAL B requirements.
 * 
 * DAL: B (hazardous failure condition)
 */

#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <limits>
#include <thread>
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include "autopilot_flight_director_test_support.h"

namespace ap {
namespace test {

class FlightPhaseStateMachineTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize aircraft configuration
        config_.name = "Test Aircraft";
        config_.max_altitude = 45000.0;
        config_.envelope_limits.max_speed_knots = {350.0, 365.0};
        config_.stall_params.base_stall_speed_kts = 65.0;

        // Create autopilot flight director
        afd_ = std::make_unique<AutopilotFlightDirector>(config_);
        afd_->initialize();
    }

    void TearDown() override {
        afd_.reset();
    }

    AircraftConfiguration config_;
    std::unique_ptr<AutopilotFlightDirector> afd_;
    
    // Helper function to create aircraft state for different flight phases
    AircraftState createStateForPhase(FlightPhase phase) {
        AircraftState state;
        
        switch (phase) {
            case FlightPhase::TAXI:
                state.altitude = 5.0;
                state.airspeed = 10.0;
                break;
            case FlightPhase::TAKEOFF_ROLL:
                state.altitude = 5.0;
                state.airspeed = 80.0;
                break;
            case FlightPhase::INITIAL_CLIMB:
                state.altitude = 100.0;
                state.airspeed = 120.0;
                break;
            case FlightPhase::CLIMB:
                state.altitude = 5000.0;
                state.airspeed = 180.0;
                break;
            case FlightPhase::CRUISE:
                state.altitude = 35000.0;
                state.temperature_c = -54.0;
                state.airspeed = 280.0;
                break;
            case FlightPhase::DESCENT:
                state.altitude = 15000.0;
                state.airspeed = 220.0;
                break;
            case FlightPhase::APPROACH:
                state.altitude = 1000.0;
                state.airspeed = 140.0;
                state.approach_captured = true;
                state.nav_valid = true;
                state.localizer_captured = true;
                state.glideslope_captured = true;
                break;
            case FlightPhase::LANDING:
                state.altitude = 30.0;
                state.airspeed = 100.0;
                break;
            case FlightPhase::ROLLOUT:
                state.altitude = 5.0;
                state.airspeed = 60.0;
                break;
            case FlightPhase::EMERGENCY:
                state.altitude = 2000.0;
                state.airspeed = 160.0;
                break;
        }
        
        return state;
    }

    StatusCode requestObservedPhase(FlightPhase phase) {
        return requestPhaseTransitionWithObservedState(*afd_, phase);
    }

    void transitionToCruise() {
        EXPECT_EQ(requestObservedPhase(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);
        EXPECT_EQ(requestObservedPhase(FlightPhase::INITIAL_CLIMB), StatusCode::OK);
        EXPECT_EQ(requestObservedPhase(FlightPhase::CLIMB), StatusCode::OK);
        EXPECT_EQ(requestObservedPhase(FlightPhase::CRUISE), StatusCode::OK);
    }

    void transitionToApproach() {
        transitionToCruise();
        EXPECT_EQ(requestObservedPhase(FlightPhase::DESCENT), StatusCode::OK);
        EXPECT_EQ(requestObservedPhase(FlightPhase::APPROACH), StatusCode::OK);
        EXPECT_EQ(
            submitCurrentAircraftState(
                *afd_, createStateForPhase(FlightPhase::APPROACH)),
            StatusCode::OK);
    }

    AircraftState createCapturedApproachState() {
        AircraftState state = createStateForPhase(FlightPhase::APPROACH);
        state.altitude = 4500.0;
        state.airspeed = 150.0;
        state.vertical_speed = -500.0;
        return state;
    }

    AircraftState createApproachCaptureBaselineState() {
        AircraftState state = createCapturedApproachState();
        state.approach_captured = false;
        state.nav_valid = false;
        state.localizer_captured = false;
        state.glideslope_captured = false;
        return state;
    }
};

/**
 * @brief Test initial flight phase state
 * Requirement: System shall initialize to TAXI phase
 */
TEST_F(FlightPhaseStateMachineTest, InitialFlightPhase) {
    FlightPhase current_phase = afd_->getCurrentFlightPhase();
    EXPECT_EQ(current_phase, FlightPhase::TAXI);
    
    FlightPhaseContext context = afd_->getFlightPhaseContext();
    EXPECT_EQ(context.current_phase, FlightPhase::TAXI);
    EXPECT_EQ(context.previous_phase, FlightPhase::TAXI);
    EXPECT_FALSE(context.transition_in_progress);
}

TEST_F(FlightPhaseStateMachineTest, FormalStateMachineActiveAfterInitialization) {
    ASSERT_TRUE(afd_->isFormalStateMachineEnabled());
    ASSERT_NE(afd_->getFormalStateMachine(), nullptr);
    EXPECT_TRUE(afd_->getFormalStateMachine()->isInitialized());
    EXPECT_EQ(afd_->getFormalStateMachine()->getCurrentState(), FlightPhase::TAXI);
}

TEST_F(FlightPhaseStateMachineTest, ManualPhaseRequestRecordedByFormalStateMachine) {
    ASSERT_EQ(requestObservedPhase(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);

    const auto evidence = afd_->getFormalStateMachineEvidence();
    ASSERT_EQ(evidence.successful_transitions, 1U);
    ASSERT_EQ(evidence.transition_history.size(), 1U);
    EXPECT_EQ(evidence.transition_history.front().trigger_event,
              FlightPhaseEvent::TAKEOFF_INITIATED);
    EXPECT_FALSE(evidence.transition_history.front().is_automatic);
    EXPECT_EQ(afd_->getFormalStateMachine()->getCurrentState(), FlightPhase::TAKEOFF_ROLL);
}

TEST_F(FlightPhaseStateMachineTest, FormalStateMachineCanBeExplicitlyDisabledAndReenabled) {
    ASSERT_EQ(afd_->enableFormalStateMachine(false), StatusCode::OK);
    ASSERT_FALSE(afd_->isFormalStateMachineEnabled());
    ASSERT_EQ(requestObservedPhase(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);

    ASSERT_EQ(afd_->enableFormalStateMachine(true), StatusCode::OK);
    ASSERT_TRUE(afd_->isFormalStateMachineEnabled());
    EXPECT_EQ(afd_->getFormalStateMachine()->getCurrentState(), FlightPhase::TAKEOFF_ROLL);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAKEOFF_ROLL);
}

/**
 * @brief Test automatic flight phase transitions
 * Requirement: System shall automatically transition between phases based on aircraft state
 */
TEST_F(FlightPhaseStateMachineTest, AutomaticFlightPhaseTransitions) {
    RecordProperty("requirements", "FR-AFDM-04");
    ASSERT_EQ(requestObservedPhase(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);
    ASSERT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAKEOFF_ROLL);

    AircraftState takeoff_state = createStateForPhase(FlightPhase::INITIAL_CLIMB);
    takeoff_state.vertical_speed = 101.0;
    ControlCommands pilot_input{};
    ASSERT_EQ(submitCurrentAircraftState(*afd_, takeoff_state, pilot_input), StatusCode::OK);
    ASSERT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::INITIAL_CLIMB);

    // Test INITIAL_CLIMB to CLIMB (automatic at 1500+ feet)
    AircraftState climb_state = createStateForPhase(FlightPhase::CLIMB);
    for (int step = 1; step <= 12; ++step) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        climb_state.altitude = 100.0 + 125.0 * step;
        climb_state.airspeed = 120.0 + 0.1 * step;
        climb_state.vertical_speed = 7500.0;
        climb_state.attitude.pitch = 29.5;
        climb_state.pitch_rate = step == 1 ? 29.5 : 0.0;
        EXPECT_EQ(submitCurrentAircraftState(*afd_, climb_state, pilot_input), StatusCode::OK);
    }
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::CLIMB);
}

TEST_F(FlightPhaseStateMachineTest, AutomaticTaxiEventUsesMeasuredGroundRollAndPower) {
    RecordProperty("requirements", "FR-AFDM-04");
    AircraftState previous_state;
    previous_state.altitude = 850.0;
    previous_state.airspeed = 20.0;
    previous_state.ground_speed = 20.0;
    previous_state.vertical_speed = 0.0;

    AircraftState current_state = previous_state;
    current_state.on_ground = false;
    current_state.airspeed = 35.0;
    current_state.ground_speed = 35.0;

    EXPECT_FALSE(determineEventFromStateChange(
        previous_state, current_state, FlightPhase::TAXI));
    ControlCommands pilot_takeoff_power{};
    pilot_takeoff_power.valid = true;
    pilot_takeoff_power.throttle = 0.95;
    EXPECT_EQ(determineEventFromStateChange(
                  previous_state, current_state, FlightPhase::TAXI,
                  &pilot_takeoff_power),
              FlightPhaseEvent::TAKEOFF_INITIATED);

    current_state.thrust_setting_pct = 90.0;
    EXPECT_EQ(determineEventFromStateChange(
                  previous_state, current_state, FlightPhase::TAXI),
              FlightPhaseEvent::TAKEOFF_INITIATED);

    current_state.ground_speed = 30.0;
    EXPECT_FALSE(determineEventFromStateChange(
        previous_state, current_state, FlightPhase::TAXI, &pilot_takeoff_power));

    current_state.ground_speed = 35.0;
    current_state.airspeed = 40.0;
    EXPECT_EQ(determineEventFromStateChange(
                  previous_state, current_state, FlightPhase::TAXI,
                  &pilot_takeoff_power),
              FlightPhaseEvent::TAKEOFF_INITIATED);

    current_state.airspeed = 35.0;
    current_state.vertical_speed = -201.0;
    EXPECT_FALSE(determineEventFromStateChange(
        previous_state, current_state, FlightPhase::TAXI, &pilot_takeoff_power));

    current_state.vertical_speed = 0.0;
    current_state.radar_altitude = 20.0;
    EXPECT_FALSE(determineEventFromStateChange(
        previous_state, current_state, FlightPhase::TAXI, &pilot_takeoff_power));

    current_state.radar_altitude = 0.0;
    current_state.airspeed = 80.0;
    current_state.ground_speed = 80.0;
    current_state.thrust_setting_pct = 0.0;
    EXPECT_FALSE(determineEventFromStateChange(
        previous_state, current_state, FlightPhase::TAKEOFF_ROLL));

    current_state.vertical_speed = 101.0;
    EXPECT_EQ(determineEventFromStateChange(
                  previous_state, current_state, FlightPhase::TAKEOFF_ROLL),
              FlightPhaseEvent::AIRBORNE);
}

TEST_F(FlightPhaseStateMachineTest, AutomaticTaxiExitUsesApplicationInputs) {
    RecordProperty("requirements", "FR-AFDM-04");
    AircraftState taxi_state = createStateForPhase(FlightPhase::TAXI);
    taxi_state.altitude = 850.0;
    taxi_state.airspeed = 30.0;
    taxi_state.ground_speed = 30.0;
    taxi_state.vertical_speed = 0.0;

    ControlCommands takeoff_power{};
    takeoff_power.valid = true;
    takeoff_power.throttle = 0.95;

    ASSERT_EQ(submitCurrentAircraftState(*afd_, taxi_state, takeoff_power),
              StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAXI);

    taxi_state.airspeed = 30.01;
    taxi_state.ground_speed = 30.01;
    ASSERT_EQ(submitCurrentAircraftState(*afd_, taxi_state, takeoff_power),
              StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAKEOFF_ROLL);

    const auto history = afd_->getFlightPhaseHistory();
    ASSERT_EQ(history.size(), 1U);
    EXPECT_EQ(history.front().new_phase, FlightPhase::TAKEOFF_ROLL);
    EXPECT_TRUE(history.front().is_automatic);
    EXPECT_EQ(afd_->getFormalStateMachineEvidence().transition_history.back().trigger_event,
              FlightPhaseEvent::TAKEOFF_INITIATED);
}

TEST_F(FlightPhaseStateMachineTest, AutomaticTaxiDoesNotTreatCruiseAsGroundRoll) {
    RecordProperty("requirements", "FR-AFDM-04");
    AircraftState cruise_state = createStateForPhase(FlightPhase::CRUISE);
    cruise_state.altitude = 35000.0;
    cruise_state.airspeed = 140.0;
    cruise_state.ground_speed = 140.0;
    cruise_state.thrust_setting_pct = 95.0;
    cruise_state.vertical_speed = 0.0;

    EXPECT_FALSE(determineEventFromStateChange(
        cruise_state, cruise_state, FlightPhase::TAXI));
    ASSERT_EQ(submitCurrentAircraftState(*afd_, cruise_state), StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAXI);
}

TEST_F(FlightPhaseStateMachineTest, AutomaticLiftoffRequiresClimbOrRadioAltitude) {
    RecordProperty("requirements", "FR-AFDM-04");
    AircraftState previous_state;
    previous_state.altitude = 850.0;
    previous_state.airspeed = 80.0;
    previous_state.ground_speed = 65.0;
    previous_state.vertical_speed = 0.0;

    AircraftState current_state = previous_state;
    EXPECT_FALSE(determineEventFromStateChange(
        previous_state, current_state, FlightPhase::TAKEOFF_ROLL));

    current_state.vertical_speed = 101.0;
    EXPECT_EQ(determineEventFromStateChange(
                  previous_state, current_state, FlightPhase::TAKEOFF_ROLL),
              FlightPhaseEvent::AIRBORNE);

    current_state.on_ground = true;
    EXPECT_FALSE(determineEventFromStateChange(
        previous_state, current_state, FlightPhase::TAKEOFF_ROLL));

    current_state.on_ground = false;
    current_state.vertical_speed = 0.0;
    current_state.radio_altitude = 11.0;
    EXPECT_EQ(determineEventFromStateChange(
                  previous_state, current_state, FlightPhase::TAKEOFF_ROLL),
              FlightPhaseEvent::AIRBORNE);

    current_state.vertical_speed = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(determineEventFromStateChange(
                  previous_state, current_state, FlightPhase::TAKEOFF_ROLL),
              FlightPhaseEvent::AIRBORNE);
}

TEST_F(FlightPhaseStateMachineTest, FormalMachineCompletesAutomaticPhaseSequence) {
    RecordProperty("requirements", "FR-AFDM-04");
    auto machine = createDefaultFlightPhaseStateMachine();
    ASSERT_TRUE(machine && machine->isInitialized());
    AircraftState previous = createStateForPhase(FlightPhase::TAXI);
    previous.ground_speed = 30.0;
    ControlCommands pilot{};
    pilot.valid = true;
    pilot.throttle = 0.95;

    const auto advance = [&](const AircraftState& sample, FlightPhaseEvent expected_event,
                             FlightPhase expected_phase) {
        const auto event = determineEventFromStateChange(
            previous, sample, machine->getCurrentState(), &pilot);
        ASSERT_EQ(event, expected_event);
        FlightPhaseEventContext context(*event, sample);
        context.is_automatic = true;
        context.pilot_input = pilot;
        context.recent_taxi_speed_evidence = hasRecentTaxiSpeedEvidence(previous, sample, true);
        ASSERT_EQ(machine->processEvent(context), TransitionResult::SUCCESS);
        ASSERT_EQ(machine->getCurrentState(), expected_phase);
        previous = sample;
    };

    auto state = createStateForPhase(FlightPhase::TAKEOFF_ROLL);
    state.ground_speed = 80.0;
    ASSERT_NO_FATAL_FAILURE(advance(state, FlightPhaseEvent::TAKEOFF_INITIATED, FlightPhase::TAKEOFF_ROLL));
    state = createStateForPhase(FlightPhase::INITIAL_CLIMB);
    state.vertical_speed = 750.0;
    ASSERT_NO_FATAL_FAILURE(advance(state, FlightPhaseEvent::AIRBORNE, FlightPhase::INITIAL_CLIMB));
    pilot.throttle = 0.7;
    state = createStateForPhase(FlightPhase::CLIMB);
    state.vertical_speed = 1500.0;
    ASSERT_NO_FATAL_FAILURE(advance(state, FlightPhaseEvent::CLIMB_ESTABLISHED, FlightPhase::CLIMB));
    state = createStateForPhase(FlightPhase::CRUISE);
    ASSERT_NO_FATAL_FAILURE(advance(state, FlightPhaseEvent::CRUISE_ALTITUDE_REACHED, FlightPhase::CRUISE));
    state.vertical_speed = -500.0;
    ASSERT_NO_FATAL_FAILURE(advance(state, FlightPhaseEvent::DESCENT_INITIATED, FlightPhase::DESCENT));
    state = createStateForPhase(FlightPhase::APPROACH);
    state.approach_captured = true;
    ASSERT_NO_FATAL_FAILURE(advance(state, FlightPhaseEvent::APPROACH_CAPTURED, FlightPhase::APPROACH));
    state = createStateForPhase(FlightPhase::LANDING);
    state.radar_altitude = 30.0;
    ASSERT_NO_FATAL_FAILURE(advance(state, FlightPhaseEvent::LANDING_THRESHOLD, FlightPhase::LANDING));
    state.on_ground = true;
    state.radar_altitude = 1.0;
    state.ground_speed = 90.0;
    ASSERT_NO_FATAL_FAILURE(advance(state, FlightPhaseEvent::TOUCHDOWN, FlightPhase::ROLLOUT));
    state.ground_speed = 20.0;
    ASSERT_NO_FATAL_FAILURE(advance(state, FlightPhaseEvent::TAXI_SPEED_REACHED, FlightPhase::TAXI));

    const auto history = machine->getTransitionHistory();
    ASSERT_EQ(history.size(), 9U);
    EXPECT_TRUE(std::all_of(history.begin(), history.end(),
                            [](const TransitionRecord& record) { return record.is_automatic; }));
}

TEST_F(FlightPhaseStateMachineTest, AutomaticDescentRejectsGroundAndNonfiniteRates) {
    RecordProperty("requirements", "FR-AFDM-04");
    AircraftState state = createStateForPhase(FlightPhase::CRUISE);
    state.vertical_speed = -201.0;
    EXPECT_EQ(determineEventFromStateChange(
                  state, state, FlightPhase::CRUISE),
              FlightPhaseEvent::DESCENT_INITIATED);

    state.on_ground = true;
    EXPECT_FALSE(determineEventFromStateChange(
        state, state, FlightPhase::CRUISE));

    state.on_ground = false;
    state.vertical_speed = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(determineEventFromStateChange(
        state, state, FlightPhase::CRUISE));
}

TEST_F(FlightPhaseStateMachineTest, AutomaticApproachCaptureRequiresAirborneFiniteAltitudeBelowLimit) {
    RecordProperty("requirements", "FR-AFDM-01, FR-AFDM-04");
    AircraftState state = createCapturedApproachState();
    EXPECT_EQ(determineEventFromStateChange(
                  state, state, FlightPhase::DESCENT),
              FlightPhaseEvent::APPROACH_CAPTURED);

    state.on_ground = true;
    EXPECT_FALSE(determineEventFromStateChange(
        state, state, FlightPhase::DESCENT));

    state.on_ground = false;
    state.altitude = 5000.0;
    EXPECT_FALSE(determineEventFromStateChange(
        state, state, FlightPhase::DESCENT));

    state.altitude = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(determineEventFromStateChange(
        state, state, FlightPhase::DESCENT));

    state.altitude = 3000.0;
    state.approach_captured = false;
    EXPECT_FALSE(determineEventFromStateChange(
        state, state, FlightPhase::DESCENT));
}

TEST_F(FlightPhaseStateMachineTest, FormalApproachCaptureGuardUsesSameFlightChecks) {
    RecordProperty("requirements", "FR-AFDM-01");
    transitionToCruise();
    ASSERT_EQ(requestObservedPhase(FlightPhase::DESCENT), StatusCode::OK);

    AircraftState state = createCapturedApproachState();
    FlightPhaseEventContext context(
        FlightPhaseEvent::APPROACH_CAPTURED, state);
    context.is_automatic = true;
    auto* machine = afd_->getFormalStateMachine();
    ASSERT_NE(machine, nullptr);
    EXPECT_TRUE(machine->canTransition(FlightPhaseEvent::APPROACH_CAPTURED, context));

    context.aircraft_state.on_ground = true;
    EXPECT_FALSE(machine->canTransition(FlightPhaseEvent::APPROACH_CAPTURED, context));

    context.aircraft_state.on_ground = false;
    context.aircraft_state.altitude = 5000.0;
    EXPECT_FALSE(machine->canTransition(FlightPhaseEvent::APPROACH_CAPTURED, context));

    context.aircraft_state.altitude = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(machine->canTransition(FlightPhaseEvent::APPROACH_CAPTURED, context));
}

TEST_F(FlightPhaseStateMachineTest, CapturePresentOnDescentEntryEmitsBothFormalEventsOnce) {
    RecordProperty("requirements", "FR-AFDM-01, FR-AFDM-04");
    transitionToCruise();

    AircraftState capture_baseline = createApproachCaptureBaselineState();
    capture_baseline.vertical_speed = 0.0;
    ASSERT_EQ(submitCurrentAircraftState(*afd_, capture_baseline), StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::CRUISE);

    AircraftState captured_state = createCapturedApproachState();
    ASSERT_EQ(submitCurrentAircraftState(*afd_, captured_state), StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::APPROACH);

    auto evidence = afd_->getFormalStateMachineEvidence();
    ASSERT_GE(evidence.transition_history.size(), 2U);
    const auto descent = evidence.transition_history.end() - 2;
    EXPECT_EQ(descent->trigger_event, FlightPhaseEvent::DESCENT_INITIATED);
    EXPECT_EQ((descent + 1)->trigger_event, FlightPhaseEvent::APPROACH_CAPTURED);
    EXPECT_TRUE(descent->is_automatic);
    EXPECT_TRUE((descent + 1)->is_automatic);

    const auto transition_count = evidence.transition_history.size();
    ASSERT_EQ(submitCurrentAircraftState(*afd_, captured_state), StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::APPROACH);
    evidence = afd_->getFormalStateMachineEvidence();
    EXPECT_EQ(evidence.transition_history.size(), transition_count);
}

TEST_F(FlightPhaseStateMachineTest, LegacyCapturePresentOnDescentEntryEmitsBothPhaseChanges) {
    RecordProperty("requirements", "FR-AFDM-04");
    auto legacy = std::make_unique<AutopilotFlightDirector>(config_);
    ASSERT_EQ(legacy->initialize(), StatusCode::OK);
    ASSERT_EQ(legacy->enableFormalStateMachine(false), StatusCode::OK);
    ASSERT_EQ(requestPhaseTransitionWithObservedState(*legacy, FlightPhase::TAKEOFF_ROLL),
              StatusCode::OK);
    ASSERT_EQ(requestPhaseTransitionWithObservedState(*legacy, FlightPhase::INITIAL_CLIMB),
              StatusCode::OK);
    ASSERT_EQ(requestPhaseTransitionWithObservedState(*legacy, FlightPhase::CLIMB),
              StatusCode::OK);
    ASSERT_EQ(requestPhaseTransitionWithObservedState(*legacy, FlightPhase::CRUISE),
              StatusCode::OK);

    AircraftState capture_baseline = createApproachCaptureBaselineState();
    capture_baseline.vertical_speed = 0.0;
    ASSERT_EQ(submitCurrentAircraftState(*legacy, capture_baseline), StatusCode::OK);
    EXPECT_EQ(legacy->getCurrentFlightPhase(), FlightPhase::CRUISE);

    ASSERT_EQ(submitCurrentAircraftState(*legacy, createCapturedApproachState()),
              StatusCode::OK);
    EXPECT_EQ(legacy->getCurrentFlightPhase(), FlightPhase::APPROACH);
    const auto history = legacy->getFlightPhaseHistory();
    ASSERT_GE(history.size(), 2U);
    EXPECT_EQ(history[history.size() - 2].new_phase, FlightPhase::DESCENT);
    EXPECT_EQ(history.back().new_phase, FlightPhase::APPROACH);
    EXPECT_TRUE(history[history.size() - 2].is_automatic);
    EXPECT_TRUE(history.back().is_automatic);
}

TEST_F(FlightPhaseStateMachineTest, ApproachCaptureActivatesOnlyAnArmedModeAtCapture) {
    RecordProperty("requirements", "FR-AFDM-04, SR-AFDM-06");
    transitionToCruise();
    ASSERT_EQ(requestObservedPhase(FlightPhase::DESCENT), StatusCode::OK);
    ASSERT_EQ(submitCurrentAircraftState(*afd_, createApproachCaptureBaselineState()),
              StatusCode::OK);

    const AircraftState captured_state = createCapturedApproachState();
    ASSERT_EQ(submitCurrentAircraftState(*afd_, captured_state), StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::APPROACH);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::NONE);

    ASSERT_EQ(afd_->armMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(submitCurrentAircraftState(*afd_, captured_state), StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::NONE);
}

TEST_F(FlightPhaseStateMachineTest, ArmedApproachModeEngagesAtCaptureAndIsConsumed) {
    RecordProperty("requirements", "FR-AFDM-04, SR-AFDM-06");
    transitionToCruise();
    ASSERT_EQ(requestObservedPhase(FlightPhase::DESCENT), StatusCode::OK);
    ASSERT_EQ(afd_->armMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(submitCurrentAircraftState(*afd_, createApproachCaptureBaselineState()),
              StatusCode::OK);

    ASSERT_EQ(submitCurrentAircraftState(*afd_, createCapturedApproachState()),
              StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::APPROACH);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::APPROACH);
    EXPECT_FALSE(afd_->isModeArmed(AutopilotMode::APPROACH));
}

TEST_F(FlightPhaseStateMachineTest, DisarmedApproachModeDoesNotEngageAtCapture) {
    RecordProperty("requirements", "FR-AFDM-04, SR-AFDM-06");
    transitionToCruise();
    ASSERT_EQ(requestObservedPhase(FlightPhase::DESCENT), StatusCode::OK);
    ASSERT_EQ(afd_->armMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(afd_->disarmMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(submitCurrentAircraftState(*afd_, createApproachCaptureBaselineState()),
              StatusCode::OK);

    ASSERT_EQ(submitCurrentAircraftState(*afd_, createCapturedApproachState()),
              StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::APPROACH);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::NONE);
    EXPECT_FALSE(afd_->isModeArmed(AutopilotMode::APPROACH));
}

TEST_F(FlightPhaseStateMachineTest, PilotOverrideTakesPriorityOverArmedApproachCapture) {
    RecordProperty("requirements", "FR-AFDM-04, SR-AFDM-06");
    transitionToCruise();
    ASSERT_EQ(requestObservedPhase(FlightPhase::DESCENT), StatusCode::OK);
    ASSERT_EQ(afd_->armMode(AutopilotMode::APPROACH), StatusCode::OK);

    AircraftState descent_state = createApproachCaptureBaselineState();
    descent_state.vertical_speed = -500.0;
    ControlCommands pilot_override{};
    pilot_override.valid = true;
    pilot_override.elevator = 0.3;
    ASSERT_EQ(submitCurrentAircraftState(*afd_, descent_state, pilot_override),
              StatusCode::OK);

    ASSERT_EQ(submitCurrentAircraftState(*afd_, createCapturedApproachState()),
              StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::APPROACH);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::NONE);
    EXPECT_TRUE(afd_->isModeArmed(AutopilotMode::APPROACH));
}

TEST_F(FlightPhaseStateMachineTest, OverrideOnCaptureSampleCannotMomentarilyEngageApproach) {
    RecordProperty("requirements", "FR-AFDM-01 FR-AFDM-04 FR-AFDM-06 SR-AFDM-06");
    transitionToCruise();
    ASSERT_EQ(requestObservedPhase(FlightPhase::DESCENT), StatusCode::OK);
    ASSERT_EQ(afd_->armMode(AutopilotMode::APPROACH), StatusCode::OK);
    const auto before = afd_->getCurrentState().mode_generation;
    ControlCommands pilot{};
    pilot.valid = true;
    pilot.elevator = 0.5;
    ASSERT_EQ(submitCurrentAircraftState(*afd_, createCapturedApproachState(), pilot), StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::APPROACH);
    EXPECT_TRUE(afd_->isPilotOverrideActive());
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::NONE);
    EXPECT_EQ(afd_->getCurrentState().mode_generation, before);
}

TEST_F(FlightPhaseStateMachineTest, CaptureLossAtLandingThresholdWaitsForCheckedReversion) {
    RecordProperty("requirements", "FR-AFDM-01, FR-AFDM-04, SR-AFDM-06");
    transitionToApproach();
    ASSERT_EQ(afd_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);

    AircraftState near_threshold = createStateForPhase(FlightPhase::APPROACH);
    near_threshold.radar_altitude = near_threshold.radio_altitude = 50.0;
    ASSERT_EQ(submitCurrentAircraftState(*afd_, near_threshold), StatusCode::OK);

    AircraftState landing_state = near_threshold;
    landing_state.radar_altitude = landing_state.radio_altitude = 49.9;
    landing_state.approach_captured = false;
    landing_state.nav_valid = false;
    landing_state.localizer_captured = false;
    landing_state.glideslope_captured = false;
    ASSERT_EQ(submitCurrentAircraftState(*afd_, landing_state), StatusCode::OK);

    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::EMERGENCY);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::GO_AROUND);
    const auto history = afd_->getFlightPhaseHistory();
    ASSERT_FALSE(history.empty());
    EXPECT_EQ(history.back().new_phase, FlightPhase::EMERGENCY);
    EXPECT_TRUE(history.back().is_automatic);
}

TEST_F(FlightPhaseStateMachineTest, LegacyPhaseTrackDetectsAutomaticTaxiAndDescent) {
    RecordProperty("requirements", "FR-AFDM-04");
    ASSERT_EQ(afd_->enableFormalStateMachine(false), StatusCode::OK);

    ControlCommands takeoff_power{};
    takeoff_power.valid = true;
    takeoff_power.throttle = 0.95;
    AircraftState taxi_state = createStateForPhase(FlightPhase::TAXI);
    taxi_state.altitude = 850.0;
    taxi_state.airspeed = 30.0;
    taxi_state.ground_speed = 30.0;
    taxi_state.vertical_speed = 0.0;
    ASSERT_EQ(submitCurrentAircraftState(*afd_, taxi_state, takeoff_power),
              StatusCode::OK);

    taxi_state.airspeed = 30.01;
    taxi_state.ground_speed = 30.01;
    ASSERT_EQ(submitCurrentAircraftState(*afd_, taxi_state, takeoff_power),
              StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAKEOFF_ROLL);

    auto legacy_cruise = std::make_unique<AutopilotFlightDirector>(config_);
    ASSERT_EQ(legacy_cruise->initialize(), StatusCode::OK);
    ASSERT_EQ(legacy_cruise->enableFormalStateMachine(false), StatusCode::OK);
    ASSERT_EQ(requestPhaseTransitionWithObservedState(*legacy_cruise, FlightPhase::TAKEOFF_ROLL),
              StatusCode::OK);
    ASSERT_EQ(requestPhaseTransitionWithObservedState(*legacy_cruise, FlightPhase::INITIAL_CLIMB),
              StatusCode::OK);
    ASSERT_EQ(requestPhaseTransitionWithObservedState(*legacy_cruise, FlightPhase::CLIMB),
              StatusCode::OK);
    ASSERT_EQ(requestPhaseTransitionWithObservedState(*legacy_cruise, FlightPhase::CRUISE),
              StatusCode::OK);

    AircraftState descent_state = createStateForPhase(FlightPhase::CRUISE);
    descent_state.vertical_speed = -201.0;
    ASSERT_EQ(submitCurrentAircraftState(*legacy_cruise, descent_state),
              StatusCode::OK);
    EXPECT_EQ(legacy_cruise->getCurrentFlightPhase(), FlightPhase::DESCENT);
}

TEST_F(FlightPhaseStateMachineTest, AutomaticDescentUsesMeasuredVerticalSpeed) {
    RecordProperty("requirements", "FR-AFDM-04");
    transitionToCruise();

    AircraftState cruise_state = createStateForPhase(FlightPhase::CRUISE);
    cruise_state.vertical_speed = -200.0;
    ASSERT_EQ(submitCurrentAircraftState(*afd_, cruise_state), StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::CRUISE);

    cruise_state.vertical_speed = -201.0;
    ASSERT_EQ(submitCurrentAircraftState(*afd_, cruise_state), StatusCode::OK);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::DESCENT);

    const auto history = afd_->getFlightPhaseHistory();
    ASSERT_EQ(history.size(), 5U);
    EXPECT_EQ(history.back().new_phase, FlightPhase::DESCENT);
    EXPECT_TRUE(history.back().is_automatic);
    EXPECT_EQ(afd_->getFormalStateMachineEvidence().transition_history.back().trigger_event,
              FlightPhaseEvent::DESCENT_INITIATED);
}

TEST_F(FlightPhaseStateMachineTest, InvalidSensorStateDoesNotReachPhaseStateMachine) {
    ASSERT_EQ(requestObservedPhase(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);

    AircraftState invalid_state = createStateForPhase(FlightPhase::INITIAL_CLIMB);
    invalid_state.altitude = 2000.0;
    invalid_state.airspeed = 700.0;

    EXPECT_EQ(
        afd_->processFlightPhaseStateMachine(invalid_state),
        StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAKEOFF_ROLL);
}

TEST_F(FlightPhaseStateMachineTest, ValidationFailureDoesNotReachPhaseStateMachine) {
    ASSERT_EQ(requestObservedPhase(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);

    AircraftState invalid_state = createStateForPhase(FlightPhase::INITIAL_CLIMB);
    invalid_state.altitude = 2000.0;
    invalid_state.airspeed = 120.0;
    invalid_state.vertical_speed = 10001.0;

    EXPECT_EQ(
        afd_->processFlightPhaseStateMachine(invalid_state),
        StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAKEOFF_ROLL);
}

/**
 * @brief Test mode availability for different flight phases
 * Requirement: Autopilot modes shall only be available in appropriate flight phases
 */
TEST_F(FlightPhaseStateMachineTest, ModeAvailabilityByPhase) {
    // Test TAXI phase - no autopilot modes available
    std::vector<AutopilotMode> taxi_modes = afd_->getValidModesForCurrentPhase();
    EXPECT_TRUE(taxi_modes.empty());
    
    // Transition to CRUISE phase
    EXPECT_EQ(requestObservedPhase(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);
    EXPECT_EQ(requestObservedPhase(FlightPhase::INITIAL_CLIMB), StatusCode::OK);
    EXPECT_EQ(requestObservedPhase(FlightPhase::CLIMB), StatusCode::OK);
    EXPECT_EQ(requestObservedPhase(FlightPhase::CRUISE), StatusCode::OK);
    
    // Test CRUISE phase - altitude and heading hold available
    std::vector<AutopilotMode> cruise_modes = afd_->getValidModesForCurrentPhase();
    EXPECT_FALSE(cruise_modes.empty());
    EXPECT_TRUE(std::find(cruise_modes.begin(), cruise_modes.end(), AutopilotMode::ALTITUDE_HOLD) != cruise_modes.end());
    EXPECT_TRUE(std::find(cruise_modes.begin(), cruise_modes.end(), AutopilotMode::HEADING_HOLD) != cruise_modes.end());
    
    // Test APPROACH phase - approach and go-around modes available
    EXPECT_EQ(requestObservedPhase(FlightPhase::DESCENT), StatusCode::OK);
    EXPECT_EQ(requestObservedPhase(FlightPhase::APPROACH), StatusCode::OK);
    
    std::vector<AutopilotMode> approach_modes = afd_->getValidModesForCurrentPhase();
    EXPECT_TRUE(std::find(approach_modes.begin(), approach_modes.end(), AutopilotMode::APPROACH) != approach_modes.end());
    EXPECT_TRUE(std::find(approach_modes.begin(), approach_modes.end(), AutopilotMode::GO_AROUND) != approach_modes.end());
}

/**
 * @brief Test mode disengagement on invalid phase transition
 * Requirement: Active modes shall be disengaged if not valid for new flight phase
 */
TEST_F(FlightPhaseStateMachineTest, ModeDisengagementOnPhaseChange) {
    // Transition to cruise and engage altitude hold
    transitionToCruise();
    ASSERT_EQ(
        submitCurrentAircraftState(*afd_, createStateForPhase(FlightPhase::CRUISE)),
        StatusCode::OK);
    EXPECT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    
    // Transition to approach phase - altitude hold should be disengaged
    EXPECT_EQ(requestObservedPhase(FlightPhase::DESCENT), StatusCode::OK);
    EXPECT_EQ(requestObservedPhase(FlightPhase::APPROACH), StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::NONE);
}

/**
 * @brief Test emergency transitions
 * Requirement: Go-around transitions shall be available from any phase
 */
TEST_F(FlightPhaseStateMachineTest, EmergencyTransitions) {
    // Test go-around from approach phase
    transitionToApproach();
    EXPECT_EQ(afd_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    
    // Engage go-around mode (should trigger emergency phase transition)
    EXPECT_EQ(afd_->engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::GO_AROUND);
}

/**
 * @brief Test flight phase transition validation
 * Requirement: Invalid flight phase transitions shall be rejected
 */
TEST_F(FlightPhaseStateMachineTest, FlightPhaseTransitionValidation) {
    // Try invalid transition from TAXI directly to CRUISE
    EXPECT_EQ(requestObservedPhase(FlightPhase::CRUISE), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAXI);
    
    // Try invalid transition from LANDING to CLIMB
    EXPECT_EQ(requestObservedPhase(FlightPhase::LANDING), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAXI);
}

/**
 * @brief Test flight phase context information
 * Requirement: System shall provide flight phase context for analysis
 */
TEST_F(FlightPhaseStateMachineTest, FlightPhaseContext) {
    FlightPhaseContext initial_context = afd_->getFlightPhaseContext();
    EXPECT_EQ(initial_context.current_phase, FlightPhase::TAXI);
    EXPECT_FALSE(initial_context.transition_in_progress);
    
    // Transition to takeoff roll
    EXPECT_EQ(requestObservedPhase(FlightPhase::TAKEOFF_ROLL), StatusCode::OK);
    
    FlightPhaseContext after_transition = afd_->getFlightPhaseContext();
    EXPECT_EQ(after_transition.current_phase, FlightPhase::TAKEOFF_ROLL);
    EXPECT_EQ(after_transition.previous_phase, FlightPhase::TAXI);
    EXPECT_EQ(after_transition.transition_reason, "Pilot requested");
}

/**
 * @brief Test mode engagement timing with flight phase state machine
 * Requirement: Mode engagement shall complete within 1 second
 */
TEST_F(FlightPhaseStateMachineTest, ModeEngagementTiming) {
    // Transition to cruise phase where modes are available
    transitionToCruise();
    ASSERT_EQ(
        submitCurrentAircraftState(*afd_, createStateForPhase(FlightPhase::CRUISE)),
        StatusCode::OK);
    
    auto start_time = std::chrono::steady_clock::now();
    EXPECT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    auto end_time = std::chrono::steady_clock::now();
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    EXPECT_LT(duration.count(), 1000);  // Should be less than 1000ms
    
    // Check timing metrics
    auto timing_metrics = afd_->getTimingMetrics();
    EXPECT_TRUE(timing_metrics.find("mode_engagement_time_ms") != timing_metrics.end());
    EXPECT_LT(timing_metrics["mode_engagement_time_ms"], 1000.0);
}

/**
 * @brief Test pilot override with flight phase awareness
 * Requirement: Pilot override shall be detected within 100ms
 */
TEST_F(FlightPhaseStateMachineTest, PilotOverrideWithPhaseAwareness) {
    // Transition to approach phase and engage approach mode
    transitionToApproach();
    EXPECT_EQ(afd_->engageMode(AutopilotMode::APPROACH), StatusCode::OK);
    
    // Create pilot input that exceeds approach phase thresholds
    ControlCommands pilot_input;
    pilot_input.elevator = 0.2;  // Above approach threshold of 0.15
    
    AircraftState state = createStateForPhase(FlightPhase::APPROACH);
    
    auto start_time = std::chrono::steady_clock::now();
    EXPECT_EQ(afd_->processInputs(state, pilot_input), StatusCode::OK);
    auto end_time = std::chrono::steady_clock::now();
    
    // Autopilot should be disengaged due to pilot override
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::NONE);
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    EXPECT_LT(duration.count(), 100);  // Should be less than 100ms
}

/**
 * @brief Test complete flight profile state machine execution
 * Requirement: System shall handle complete flight profile transitions
 */
TEST_F(FlightPhaseStateMachineTest, CompleteFlightProfile) {
    // Simulate complete flight profile
    std::vector<FlightPhase> flight_profile = {
        FlightPhase::TAXI,
        FlightPhase::TAKEOFF_ROLL,
        FlightPhase::INITIAL_CLIMB,
        FlightPhase::CLIMB,
        FlightPhase::CRUISE,
        FlightPhase::DESCENT,
        FlightPhase::APPROACH,
        FlightPhase::LANDING,
        FlightPhase::ROLLOUT,
        FlightPhase::TAXI
    };
    
    // Start with taxi phase
    EXPECT_EQ(afd_->getCurrentFlightPhase(), FlightPhase::TAXI);
    
    // Test each transition in the profile
    for (size_t i = 1; i < flight_profile.size(); ++i) {
        FlightPhase target_phase = flight_profile[i];
        
        EXPECT_EQ(requestObservedPhase(target_phase), StatusCode::OK);
        EXPECT_EQ(afd_->getCurrentFlightPhase(), target_phase);
        
        // Verify we're in the expected phase (some transitions may be automatic)
        FlightPhase current_phase = afd_->getCurrentFlightPhase();
        
        // For phases that transition automatically, we might skip to the next phase
        if (target_phase == FlightPhase::LANDING || target_phase == FlightPhase::ROLLOUT) {
            // These phases transition quickly, check we're not in the previous phase
            EXPECT_NE(current_phase, flight_profile[i-1]);
        }
    }
}

} // namespace test
} // namespace ap
