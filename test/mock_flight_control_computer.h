#ifndef MOCK_FLIGHT_CONTROL_COMPUTER_H
#define MOCK_FLIGHT_CONTROL_COMPUTER_H

#include <gmock/gmock.h>
#include "flight_control_computer.h"

class MockFlightControlComputer : public ap::FlightControlComputer {
public:
    MockFlightControlComputer() : FlightControlComputer(50.0) {}

    MOCK_METHOD(ap::StatusCode, initialize, ());
    MOCK_METHOD(ap::StatusCode, start, ());
    MOCK_METHOD(ap::StatusCode, stop, ());
    MOCK_METHOD(ap::StatusCode, setMode, (ap::AutopilotMode));
    MOCK_METHOD(ap::AutopilotMode, getMode, (), (const));
    MOCK_METHOD(ap::StatusCode, updateSensorData, (const ap::SensorData&));
    MOCK_METHOD(ap::ControlCommands, getControlCommands, (), (const));
    MOCK_METHOD(ap::StatusCode, setControlCommands, (const ap::ControlCommands&));
    MOCK_METHOD(bool, isHealthy, (), (const));
    MOCK_METHOD(double, getCpuUtilization, (), (const));
    MOCK_METHOD(ap::Milliseconds, getLastCycleTime, (), (const));
};

#endif // MOCK_FLIGHT_CONTROL_COMPUTER_H
