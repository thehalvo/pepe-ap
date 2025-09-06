#ifndef MOCK_AUTOPILOT_FLIGHT_DIRECTOR_H
#define MOCK_AUTOPILOT_FLIGHT_DIRECTOR_H

#include <gmock/gmock.h>
#include "autopilot_flight_director.h"

class MockAutopilotFlightDirector : public ap::AutopilotFlightDirector {
public:
    MOCK_METHOD(ap::StatusCode, initialize, (), (override));
    MOCK_METHOD(ap::StatusCode, setMode, (ap::AutopilotMode), (override));
    MOCK_METHOD(ap::AutopilotMode, getCurrentMode, (), (const, override));
    MOCK_METHOD(ap::StatusCode, updateState, (const ap::AircraftState&, const ap::SensorData&), (override));
    MOCK_METHOD(ap::ControlCommands, getControlCommands, (), (const, override));
    MOCK_METHOD(bool, isEngaged, (), (const, override));
    MOCK_METHOD(bool, isHealthy, (), (const, override));
    MOCK_METHOD(ap::StatusCode, requestModeChange, (ap::AutopilotMode), (override));
    
    // Add other required mock methods as needed
};

#endif // MOCK_AUTOPILOT_FLIGHT_DIRECTOR_H