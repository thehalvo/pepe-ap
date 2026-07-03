/**
 * @file flight_phase_state_machine_test.cpp
 * @brief Unit tests for DR-AFDM-01 Formal State Machine Framework
 *
 * Tests the FlightPhaseStateMachine class to verify compliance with
 * DO-178C DAL B requirements for formal state machine architecture.
 *
 * @requirement DR-AFDM-01 State machine architecture for mode management
 * @requirement DR-AFDM-02 Log all mode transitions with timestamps
 * @requirement FR-AFDM-04 Explicit transition rules between modes
 * @requirement VR-AFDM-01 DO-178C requirement based testing
 */

#include <gtest/gtest.h>
#include "flight_phase_state_machine.h"
#include <chrono>
#include <thread>
#include <vector>

namespace ap {
namespace test {

class FlightPhaseStateMachineTest : public ::testing::Test {
protected:
    void SetUp() override {
        StateMachineConfig config;
        config.initial_state = FlightPhase::TAXI;
        config.enable_logging = false;  // Disable logging in tests
        config.generate_certification_evidence = true;
        config.max_history_size = 100;

        state_machine_ = std::make_unique<FlightPhaseStateMachine>(config);
    }

    void TearDown() override {
        state_machine_.reset();
    }

    std::unique_ptr<FlightPhaseStateMachine> state_machine_;

    FlightPhaseEventContext createContext(FlightPhaseEvent event, const AircraftState& state = AircraftState{}) {
        FlightPhaseEventContext context;
        context.event = event;
        context.aircraft_state = state;
        context.event_time = std::chrono::steady_clock::now();
        context.event_source = "test";
        context.is_automatic = false;
        return context;
    }

    AircraftState createAircraftState(double altitude, double airspeed, double vs, bool on_ground) {
        AircraftState state;
        state.altitude = altitude;
        state.radar_altitude = altitude;
        state.airspeed = airspeed;
        state.vertical_speed = vs;
        state.on_ground = on_ground;
        state.ground_speed = airspeed * 0.9;
        return state;
    }
};

// Test initialization
TEST_F(FlightPhaseStateMachineTest, InitializationSucceeds) {
    ASSERT_FALSE(state_machine_->isInitialized());

    StatusCode result = state_machine_->initialize();
    ASSERT_EQ(result, StatusCode::OK);
    ASSERT_TRUE(state_machine_->isInitialized());
}

TEST_F(FlightPhaseStateMachineTest, InitialStateIsTaxi) {
    state_machine_->initialize();
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::TAXI);
}

TEST_F(FlightPhaseStateMachineTest, DoubleInitializationReturnsAlreadyInitialized) {
    state_machine_->initialize();
    StatusCode result = state_machine_->initialize();
    ASSERT_EQ(result, StatusCode::ALREADY_INITIALIZED);
}

// Test valid transitions
TEST_F(FlightPhaseStateMachineTest, TaxiToTakeoffRollTransition) {
    state_machine_->initialize();

    AircraftState state = createAircraftState(0, 20, 0, true);
    FlightPhaseEventContext context = createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state);

    TransitionResult result = state_machine_->processEvent(context);
    ASSERT_EQ(result, TransitionResult::SUCCESS);
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::TAKEOFF_ROLL);
    ASSERT_EQ(state_machine_->getPreviousState(), FlightPhase::TAXI);
}

TEST_F(FlightPhaseStateMachineTest, TakeoffRollToInitialClimbTransition) {
    state_machine_->initialize();

    // First transition to TAKEOFF_ROLL
    AircraftState state1 = createAircraftState(0, 20, 0, true);
    state_machine_->processEvent(createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state1));

    // Then transition to INITIAL_CLIMB
    AircraftState state2;
    state2.altitude = 100;
    state2.radar_altitude = 100;
    state2.vertical_speed = 1500;
    state2.on_ground = false;

    FlightPhaseEventContext context = createContext(FlightPhaseEvent::AIRBORNE, state2);
    TransitionResult result = state_machine_->processEvent(context);

    ASSERT_EQ(result, TransitionResult::SUCCESS);
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::INITIAL_CLIMB);
}

TEST_F(FlightPhaseStateMachineTest, CompleteFlightProfile) {
    state_machine_->initialize();

    // TAXI -> TAKEOFF_ROLL
    AircraftState state = createAircraftState(0, 20, 0, true);
    ASSERT_EQ(state_machine_->processEvent(createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state)),
              TransitionResult::SUCCESS);
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::TAKEOFF_ROLL);

    // TAKEOFF_ROLL -> INITIAL_CLIMB
    state.altitude = 100;
    state.radar_altitude = 100;
    state.vertical_speed = 1500;
    state.on_ground = false;
    ASSERT_EQ(state_machine_->processEvent(createContext(FlightPhaseEvent::AIRBORNE, state)),
              TransitionResult::SUCCESS);
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::INITIAL_CLIMB);

    // INITIAL_CLIMB -> CLIMB
    state.altitude = 2000;
    state.radar_altitude = 2000;
    ASSERT_EQ(state_machine_->processEvent(createContext(FlightPhaseEvent::CLIMB_ESTABLISHED, state)),
              TransitionResult::SUCCESS);
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::CLIMB);

    // CLIMB -> CRUISE
    state.altitude = 35000;
    state.vertical_speed = 50;
    ASSERT_EQ(state_machine_->processEvent(createContext(FlightPhaseEvent::CRUISE_ALTITUDE_REACHED, state)),
              TransitionResult::SUCCESS);
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::CRUISE);

    // CRUISE -> DESCENT
    state.vertical_speed = -1000;
    ASSERT_EQ(state_machine_->processEvent(createContext(FlightPhaseEvent::DESCENT_INITIATED, state)),
              TransitionResult::SUCCESS);
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::DESCENT);

    // Verify transition count
    ASSERT_EQ(state_machine_->getTransitionCount(), 5);
}

// Test invalid transitions
TEST_F(FlightPhaseStateMachineTest, InvalidTransitionFromTaxi) {
    state_machine_->initialize();

    // Cannot go directly from TAXI to CLIMB
    AircraftState state = createAircraftState(1000, 150, 1000, false);
    FlightPhaseEventContext context = createContext(FlightPhaseEvent::CLIMB_ESTABLISHED, state);

    TransitionResult result = state_machine_->processEvent(context);
    ASSERT_EQ(result, TransitionResult::INVALID_TRANSITION);
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::TAXI);
}

TEST_F(FlightPhaseStateMachineTest, ProcessEventWithoutInitializationFails) {
    AircraftState state = createAircraftState(0, 20, 0, true);
    FlightPhaseEventContext context = createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state);

    TransitionResult result = state_machine_->processEvent(context);
    ASSERT_EQ(result, TransitionResult::INVALID_TRANSITION);
}

// Test guard conditions
TEST_F(FlightPhaseStateMachineTest, GuardRejectsInvalidState) {
    state_machine_->initialize();

    // Takeoff initiated but speed too high (guard should reject)
    AircraftState state = createAircraftState(0, 200, 0, true);  // Too fast for taxi
    FlightPhaseEventContext context = createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state);

    // The guard checks that airspeed < 40 and altitude < 50
    TransitionResult result = state_machine_->processEvent(context);
    ASSERT_EQ(result, TransitionResult::GUARD_REJECTED);
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::TAXI);
}

// Test emergency transitions
TEST_F(FlightPhaseStateMachineTest, GoAroundFromApproach) {
    state_machine_->initialize();

    // Manually set up to APPROACH state through valid transitions
    AircraftState state;
    state.altitude = 0;
    state.radar_altitude = 0;
    state.airspeed = 20;
    state.on_ground = true;

    state_machine_->processEvent(createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state));

    state.altitude = 100;
    state.radar_altitude = 100;
    state.vertical_speed = 1500;
    state.on_ground = false;
    state_machine_->processEvent(createContext(FlightPhaseEvent::AIRBORNE, state));

    state.altitude = 2000;
    state.radar_altitude = 2000;
    state_machine_->processEvent(createContext(FlightPhaseEvent::CLIMB_ESTABLISHED, state));

    state.altitude = 35000;
    state.vertical_speed = 50;
    state_machine_->processEvent(createContext(FlightPhaseEvent::CRUISE_ALTITUDE_REACHED, state));

    state.vertical_speed = -1000;
    state_machine_->processEvent(createContext(FlightPhaseEvent::DESCENT_INITIATED, state));

    state.altitude = 3000;
    state.approach_captured = true;
    state_machine_->processEvent(createContext(FlightPhaseEvent::APPROACH_CAPTURED, state));

    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::APPROACH);

    // Go around
    state.vertical_speed = 2000;
    TransitionResult result = state_machine_->processEvent(createContext(FlightPhaseEvent::GO_AROUND_INITIATED, state));
    ASSERT_EQ(result, TransitionResult::SUCCESS);
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::EMERGENCY);
}

// Test certification evidence
TEST_F(FlightPhaseStateMachineTest, CertificationEvidenceGenerated) {
    state_machine_->initialize();

    // Perform some transitions
    AircraftState state = createAircraftState(0, 20, 0, true);
    state_machine_->processEvent(createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state));

    state.altitude = 100;
    state.radar_altitude = 100;
    state.vertical_speed = 1500;
    state.on_ground = false;
    state_machine_->processEvent(createContext(FlightPhaseEvent::AIRBORNE, state));

    StateMachineCertificationEvidence evidence = state_machine_->getCertificationEvidence();

    ASSERT_EQ(evidence.total_transitions, 2);
    ASSERT_EQ(evidence.successful_transitions, 2);
    ASSERT_EQ(evidence.guard_rejections, 0);
    ASSERT_EQ(evidence.invalid_transitions, 0);
    ASSERT_EQ(evidence.transition_history.size(), 2);
}

TEST_F(FlightPhaseStateMachineTest, TransitionHistoryRecorded) {
    state_machine_->initialize();

    AircraftState state = createAircraftState(0, 20, 0, true);
    state_machine_->processEvent(createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state));

    std::vector<TransitionRecord> history = state_machine_->getTransitionHistory();
    ASSERT_EQ(history.size(), 1);

    const TransitionRecord& record = history[0];
    ASSERT_EQ(record.from_state, FlightPhase::TAXI);
    ASSERT_EQ(record.to_state, FlightPhase::TAKEOFF_ROLL);
    ASSERT_EQ(record.trigger_event, FlightPhaseEvent::TAKEOFF_INITIATED);
    ASSERT_EQ(record.result, TransitionResult::SUCCESS);
    ASSERT_GT(record.sequence_number, 0);
}

// Test state entry counts
TEST_F(FlightPhaseStateMachineTest, StateEntryCountsTracked) {
    state_machine_->initialize();

    AircraftState state = createAircraftState(0, 20, 0, true);

    // TAXI -> TAKEOFF_ROLL
    state_machine_->processEvent(createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state));

    ASSERT_EQ(state_machine_->getStateEntryCount(FlightPhase::TAXI), 1);      // Initial
    ASSERT_EQ(state_machine_->getStateEntryCount(FlightPhase::TAKEOFF_ROLL), 1);
}

// Test reset
TEST_F(FlightPhaseStateMachineTest, ResetReturnsToInitialState) {
    state_machine_->initialize();

    AircraftState state = createAircraftState(0, 20, 0, true);
    state_machine_->processEvent(createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state));

    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::TAKEOFF_ROLL);

    state_machine_->reset();
    ASSERT_EQ(state_machine_->getCurrentState(), FlightPhase::TAXI);
}

// Test valid events query
TEST_F(FlightPhaseStateMachineTest, ValidEventsFromTaxi) {
    state_machine_->initialize();

    std::vector<FlightPhaseEvent> valid_events = state_machine_->getValidEvents();

    // From TAXI, only TAKEOFF_INITIATED and EMERGENCY_DECLARED should be valid
    bool found_takeoff = std::find(valid_events.begin(), valid_events.end(),
                                   FlightPhaseEvent::TAKEOFF_INITIATED) != valid_events.end();
    ASSERT_TRUE(found_takeoff);
}

// Test canTransition
TEST_F(FlightPhaseStateMachineTest, CanTransitionCheck) {
    state_machine_->initialize();

    AircraftState valid_state = createAircraftState(0, 20, 0, true);
    FlightPhaseEventContext valid_context = createContext(FlightPhaseEvent::TAKEOFF_INITIATED, valid_state);

    ASSERT_TRUE(state_machine_->canTransition(FlightPhaseEvent::TAKEOFF_INITIATED, valid_context));

    // Invalid transition from TAXI
    ASSERT_FALSE(state_machine_->canTransition(FlightPhaseEvent::CRUISE_ALTITUDE_REACHED));
}

// Test transition callback
TEST_F(FlightPhaseStateMachineTest, TransitionCallbackInvoked) {
    state_machine_->initialize();

    bool callback_invoked = false;
    TransitionRecord captured_record;

    state_machine_->setTransitionCallback([&](const TransitionRecord& record) {
        callback_invoked = true;
        captured_record = record;
    });

    AircraftState state = createAircraftState(0, 20, 0, true);
    state_machine_->processEvent(createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state));

    ASSERT_TRUE(callback_invoked);
    ASSERT_EQ(captured_record.from_state, FlightPhase::TAXI);
    ASSERT_EQ(captured_record.to_state, FlightPhase::TAKEOFF_ROLL);
}

// Test certification report generation
TEST_F(FlightPhaseStateMachineTest, CertificationReportGenerated) {
    state_machine_->initialize();

    AircraftState state = createAircraftState(0, 20, 0, true);
    state_machine_->processEvent(createContext(FlightPhaseEvent::TAKEOFF_INITIATED, state));

    std::string report = state_machine_->generateCertificationReport();

    // Verify report contains key sections
    ASSERT_FALSE(report.empty());
    ASSERT_NE(report.find("FORMAL STATE MACHINE CERTIFICATION REPORT"), std::string::npos);
    ASSERT_NE(report.find("DR-AFDM-01"), std::string::npos);
    ASSERT_NE(report.find("TRANSITION STATISTICS"), std::string::npos);
    ASSERT_NE(report.find("STATE ENTRY COUNTS"), std::string::npos);
    ASSERT_NE(report.find("COMPLIANCE VERIFICATION"), std::string::npos);
}

// Test time in state tracking
TEST_F(FlightPhaseStateMachineTest, TimeInStateTracked) {
    state_machine_->initialize();

    // Wait a bit to accumulate time
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    auto time_in_state = state_machine_->getTimeInCurrentState();
    ASSERT_GT(time_in_state.count(), 0);
}

// Test string conversion utilities
TEST_F(FlightPhaseStateMachineTest, StringConversions) {
    ASSERT_EQ(FlightPhaseStateMachine::phaseToString(FlightPhase::TAXI), "TAXI");
    ASSERT_EQ(FlightPhaseStateMachine::phaseToString(FlightPhase::CRUISE), "CRUISE");

    ASSERT_EQ(FlightPhaseStateMachine::eventToString(FlightPhaseEvent::TAKEOFF_INITIATED), "TAKEOFF_INITIATED");
    ASSERT_EQ(FlightPhaseStateMachine::eventToString(FlightPhaseEvent::GO_AROUND_INITIATED), "GO_AROUND_INITIATED");

    ASSERT_EQ(FlightPhaseStateMachine::resultToString(TransitionResult::SUCCESS), "SUCCESS");
    ASSERT_EQ(FlightPhaseStateMachine::resultToString(TransitionResult::GUARD_REJECTED), "GUARD_REJECTED");
}

// Test state definitions
TEST_F(FlightPhaseStateMachineTest, StateDefinitionsAvailable) {
    state_machine_->initialize();

    auto taxi_def = state_machine_->getStateDefinition(FlightPhase::TAXI);
    ASSERT_TRUE(taxi_def.has_value());
    ASSERT_EQ(taxi_def->name, "TAXI");
    ASSERT_FALSE(taxi_def->is_terminal);

    auto invalid_def = state_machine_->getStateDefinition(static_cast<FlightPhase>(255));
    ASSERT_FALSE(invalid_def.has_value());
}

// Test transition table
TEST_F(FlightPhaseStateMachineTest, TransitionTableAvailable) {
    state_machine_->initialize();

    std::vector<FormalTransitionDefinition> transitions = state_machine_->getTransitionTable();
    ASSERT_GT(transitions.size(), 0);

    // Find TAXI -> TAKEOFF_ROLL transition
    bool found_taxi_to_takeoff = false;
    for (const auto& t : transitions) {
        if (t.from_state == FlightPhase::TAXI && t.to_state == FlightPhase::TAKEOFF_ROLL) {
            found_taxi_to_takeoff = true;
            ASSERT_EQ(t.trigger_event, FlightPhaseEvent::TAKEOFF_INITIATED);
            break;
        }
    }
    ASSERT_TRUE(found_taxi_to_takeoff);
}

// Test factory function
TEST_F(FlightPhaseStateMachineTest, FactoryCreatesValidStateMachine) {
    auto fsm = createDefaultFlightPhaseStateMachine();
    ASSERT_NE(fsm, nullptr);
    ASSERT_TRUE(fsm->isInitialized());
    ASSERT_EQ(fsm->getCurrentState(), FlightPhase::TAXI);
}

// Test event detection from state changes
TEST_F(FlightPhaseStateMachineTest, EventDetectionFromStateChanges) {
    AircraftState prev_state;
    prev_state.on_ground = true;
    prev_state.vertical_speed = 0;
    prev_state.radar_altitude = 0;

    AircraftState curr_state;
    curr_state.on_ground = false;
    curr_state.vertical_speed = 1500;
    curr_state.radar_altitude = 100;

    auto event = determineEventFromStateChange(prev_state, curr_state, FlightPhase::TAKEOFF_ROLL);
    ASSERT_TRUE(event.has_value());
    ASSERT_EQ(event.value(), FlightPhaseEvent::AIRBORNE);
}

// Test concurrent access safety
TEST_F(FlightPhaseStateMachineTest, ConcurrentAccessSafe) {
    state_machine_->initialize();

    std::atomic<int> success_count{0};
    std::vector<std::thread> threads;

    // Create multiple threads reading state
    for (int i = 0; i < 10; i++) {
        threads.emplace_back([this, &success_count]() {
            for (int j = 0; j < 100; j++) {
                FlightPhase phase = state_machine_->getCurrentState();
                if (phase == FlightPhase::TAXI) {
                    success_count++;
                }
            }
        });
    }

    for (auto& t : threads) {
        t.join();
    }

    ASSERT_EQ(success_count, 1000);
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
