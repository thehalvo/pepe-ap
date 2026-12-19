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

}

#endif
