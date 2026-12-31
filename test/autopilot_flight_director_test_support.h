#ifndef AUTOPILOT_FLIGHT_DIRECTOR_TEST_SUPPORT_H
#define AUTOPILOT_FLIGHT_DIRECTOR_TEST_SUPPORT_H

#include "autopilot_flight_director.h"

namespace ap::test {

inline StatusCode submitCurrentAircraftState(
    AutopilotFlightDirector& director,
    AircraftState state,
    const ControlCommands& pilot_input = {}) {
    if (state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE) {
        state.timestamp = std::chrono::steady_clock::now();
    }
    return director.processInputs(state, pilot_input);
}

inline StatusCode requestPhaseTransitionWithObservedState(
    AutopilotFlightDirector& director,
    FlightPhase target_phase) {
    struct PhaseObservation {
        FlightPhase target_phase;
        FlightPhase current_phase;
        double altitude;
        double airspeed;
        double vertical_speed;
        bool on_ground;
        bool gear_down;
        bool approach_captured;
    };
    static constexpr PhaseObservation observations[] = {
        {FlightPhase::TAKEOFF_ROLL, FlightPhase::TAXI, 0.0, 20.0, 0.0, true, true, false},
        {FlightPhase::INITIAL_CLIMB, FlightPhase::TAKEOFF_ROLL, 100.0, 100.0, 500.0, false, false, false},
        {FlightPhase::CLIMB, FlightPhase::INITIAL_CLIMB, 2000.0, 140.0, 1000.0, false, false, false},
        {FlightPhase::CRUISE, FlightPhase::CLIMB, 12000.0, 200.0, 0.0, false, false, false},
        {FlightPhase::DESCENT, FlightPhase::CRUISE, 12000.0, 200.0, -1000.0, false, false, false},
        {FlightPhase::APPROACH, FlightPhase::DESCENT, 3000.0, 150.0, -500.0, false, false, true},
        {FlightPhase::LANDING, FlightPhase::APPROACH, 30.0, 100.0, -500.0, false, false, true},
        {FlightPhase::ROLLOUT, FlightPhase::LANDING, 5.0, 60.0, 0.0, true, true, false},
        {FlightPhase::TAXI, FlightPhase::ROLLOUT, 0.0, 10.0, 0.0, true, true, false}};

    const PhaseObservation* observation = nullptr;
    for (const auto& candidate : observations) {
        if (candidate.target_phase == target_phase) {
            observation = &candidate;
            break;
        }
    }
    if (!observation) return StatusCode::ERROR_INVALID_PARAMETER;

    AircraftState state{};
    state.flight_phase = observation->current_phase;
    state.altitude = observation->altitude;
    state.temperature_c = 15.0 - state.altitude * 0.00198;
    state.airspeed = observation->airspeed;
    state.vertical_speed = observation->vertical_speed;
    state.on_ground = observation->on_ground;
    state.gear_down = observation->gear_down;
    state.nav_valid = observation->approach_captured;
    state.approach_captured = observation->approach_captured;
    state.sensor_validity_flags = 0xFFFFU;
    state.radar_altitude = state.altitude;
    state.radio_altitude = state.altitude;
    state.ground_speed = state.airspeed;
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.airspeed_primary_valid = true;
    state.sensor_status.updateAggregateStatus();
    // Each setup snapshot represents a different stage of flight. Start a
    // separate measurement history for it and for the scenario that follows.
    auto* validator = director.getSensorInputValidator();
    if (!validator) return StatusCode::ERROR_NOT_INITIALIZED;
    const auto initial_status = validator->initialize();
    if (initial_status != StatusCode::OK) return initial_status;
    state.timestamp = std::chrono::steady_clock::now();
    const StatusCode observation_result = director.updateScheduledAircraftState(state);
    if (observation_result != StatusCode::OK) return observation_result;
    const auto result = director.requestFlightPhaseTransition(target_phase);
    if (result != StatusCode::OK) return result;
    return validator->initialize();
}

}

#endif
