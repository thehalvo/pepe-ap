#pragma once

#include <memory>
#include <string>
#include <chrono>
#include <functional>
#include "ap_types.h"

namespace autopilot {

using ap::StatusCode;
using ap::Feet;
using ap::Knots;
using ap::Degrees;
using ap::FeetPerMinute;
using ap::AircraftState;

enum class TurnDirection : uint8_t {
    LEFT = 0,
    RIGHT = 1
};

enum class CommandType : uint8_t {
    ALTITUDE,
    ALTITUDE_SELECT,
    HEADING,
    HEADING_SELECT,
    SPEED,
    SPEED_SELECT,
    VERTICAL_SPEED,
    VERTICAL_SPEED_SELECT,
    DIRECT_TO,
    MACH,
    MACH_SELECT
};

struct AutopilotCommand {
    CommandType type = CommandType::ALTITUDE;
    double value = 0.0;
    Feet altitude_target = 0.0;
    FeetPerMinute vertical_speed_target = 0.0;
    Degrees heading_target = 0.0;
    Knots speed_target = 0.0;
    double mach_target = 0.0;
    std::string waypoint;
    TurnDirection turn_direction = TurnDirection::RIGHT;
    std::chrono::system_clock::time_point timestamp;
};

class AutopilotInterface {
public:
    virtual ~AutopilotInterface() = default;

    virtual StatusCode setTargetAltitude(Feet altitude) = 0;
    virtual StatusCode setAltitudeTarget(Feet altitude) = 0;
    virtual StatusCode setTargetHeading(Degrees heading) = 0;
    virtual StatusCode setHeadingTarget(Degrees heading) = 0;
    virtual StatusCode setTargetSpeed(Knots speed) = 0;
    virtual StatusCode setSpeedTarget(Knots speed) = 0;
    virtual StatusCode setTargetMach(double mach) = 0;
    virtual StatusCode setMachTarget(double mach) = 0;
    virtual StatusCode setVerticalSpeed(FeetPerMinute vs) = 0;
    virtual StatusCode setVerticalSpeedTarget(FeetPerMinute vs) = 0;
    virtual StatusCode setTurnDirection(TurnDirection direction) = 0;
    virtual StatusCode setDirectToWaypoint(const std::string& waypoint) = 0;
    virtual StatusCode directTo(const std::string& waypoint) = 0;

    virtual StatusCode engage() = 0;
    virtual StatusCode disengage() = 0;
    virtual StatusCode engageMode(ap::AutopilotMode mode) = 0;
    virtual bool isEngaged() const = 0;
    virtual bool isConnected() const = 0;

    virtual AircraftState getCurrentState() const = 0;
    virtual Feet getCurrentAltitude() const = 0;
    virtual Degrees getCurrentHeading() const = 0;
    virtual Knots getCurrentSpeed() const = 0;
    virtual std::string getActiveWaypoint() const = 0;
};

} // namespace autopilot
