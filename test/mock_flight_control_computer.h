#ifndef MOCK_FLIGHT_CONTROL_COMPUTER_H
#define MOCK_FLIGHT_CONTROL_COMPUTER_H

#include <gmock/gmock.h>
#include "flight_control_computer.h"

class MockFlightControlComputer : public ap::FlightControlComputer {
public:
    MockFlightControlComputer() : FlightControlComputer(50.0) {}
    
    MOCK_METHOD(ap::StatusCode, initialize, (), (override));
    MOCK_METHOD(ap::StatusCode, start, (), (override));
    MOCK_METHOD(ap::StatusCode, stop, (), (override));
    MOCK_METHOD(ap::StatusCode, setMode, (ap::AutopilotMode), (override));
    MOCK_METHOD(ap::AutopilotMode, getMode, (), (const, override));
    MOCK_METHOD(ap::StatusCode, updateSensorData, (const ap::SensorData&), (override));
    MOCK_METHOD(ap::ControlCommands, getControlCommands, (), (const, override));
    MOCK_METHOD(ap::StatusCode, setControlCommands, (const ap::ControlCommands&), (override));
    MOCK_METHOD(bool, isHealthy, (), (const, override));
    MOCK_METHOD(double, getCpuUtilization, (), (const, override));
    MOCK_METHOD(ap::Milliseconds, getLastCycleTime, (), (const, override));
    
    // Add other required mock methods as needed
};

#endif // MOCK_FLIGHT_CONTROL_COMPUTER_H