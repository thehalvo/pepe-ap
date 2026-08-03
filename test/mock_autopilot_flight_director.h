#ifndef MOCK_AUTOPILOT_FLIGHT_DIRECTOR_H
#define MOCK_AUTOPILOT_FLIGHT_DIRECTOR_H

#include <gmock/gmock.h>
#include "autopilot_flight_director.h"

class MockAutopilotFlightDirector : public ap::AutopilotFlightDirector {
public:
    MockAutopilotFlightDirector() : ap::AutopilotFlightDirector(ap::AircraftConfiguration{}) {}

    MOCK_METHOD(ap::AutopilotMode, getCurrentMode, (), (const));
    MOCK_METHOD(ap::StatusCode, requestModeChange, (ap::AutopilotMode));
    MOCK_METHOD(bool, isEngaged, (), (const));
    MOCK_METHOD(bool, isHealthy, (), (const));
    MOCK_METHOD(ap::AutopilotState, getCurrentState, (), (const));
    MOCK_METHOD(bool, isSystemHealthy, (), (const));
};

#endif // MOCK_AUTOPILOT_FLIGHT_DIRECTOR_H