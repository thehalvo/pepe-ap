#ifndef AP_TYPES_H
#define AP_TYPES_H

#include <array>
#include <chrono>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Common types used throughout the autopilot system
 */

// Basic unit types with physical dimensions
using Seconds = double;  
using Milliseconds = double;
using Hertz = double;
using Degrees = double;
using Radians = double;
using Knots = double;
using Feet = double;
using MetersPerSecond = double;
using DegreesPerSecond = double;
using RadiansPerSecond = double;

// Time point for scheduling and monitoring
using TimePoint = std::chrono::steady_clock::time_point;
using Duration = std::chrono::steady_clock::duration;

/**
 * @brief Flight phases following typical aircraft operation profile
 */
enum class FlightPhase {
    TAXI,               // Ground operations - taxi
    TAKEOFF_ROLL,       // Takeoff roll on runway
    INITIAL_CLIMB,      // Initial climb after takeoff (0-1500 ft AGL)
    CLIMB,              // Climb to cruise altitude
    CRUISE,             // Cruise flight
    DESCENT,            // Descent from cruise altitude
    APPROACH,           // Approach phase for landing
    LANDING,            // Landing phase
    ROLLOUT,            // Landing rollout
    EMERGENCY           // Emergency procedures active
};

/**
 * @brief Environmental conditions affecting sensor performance and filter tuning
 */
enum class EnvironmentalCondition {
    CALM,               // Calm conditions - minimal turbulence
    LIGHT_TURBULENCE,   // Light turbulence - minor atmospheric disturbances
    MODERATE_TURBULENCE,// Moderate turbulence - noticeable atmospheric disturbances
    SEVERE_TURBULENCE,  // Severe turbulence - significant atmospheric disturbances
    ICING,              // Icing conditions - may affect sensor performance
    PRECIPITATION,      // Rain/snow conditions affecting sensors
    HIGH_WIND,          // High wind conditions
    THERMAL_ACTIVITY,   // Thermal updrafts/downdrafts
    UNKNOWN             // Conditions not determined
};

/**
 * @brief Enum for different autopilot modes
 */
enum class AutopilotMode {
    NONE,               // No autopilot engaged
    ALTITUDE_HOLD,      // Maintain current altitude
    HEADING_HOLD,       // Maintain current heading
    APPROACH,           // Approach mode for landing
    GO_AROUND,          // Go around mode
    CLIMB,              // Climb to target altitude
    DESCENT,            // Descend to target altitude
    LNAV,               // Lateral Navigation - FMS flight plan following
    VNAV,               // Vertical Navigation - FMS vertical profile following
    LNAV_VNAV,          // Combined lateral and vertical FMS navigation
    APPROACH_LNAV,      // Approach mode with FMS lateral navigation
    APPROACH_VNAV       // Approach mode with FMS vertical navigation
};

/**
 * @brief Enum for development assurance levels as per DO-178C
 */
enum class DAL {
    A,  // Catastrophic failure condition
    B,  // Hazardous failure condition
    C,  // Major failure condition
    D,  // Minor failure condition
    E   // No safety effect
};

/**
 * @brief Aircraft attitude representation
 */
struct Attitude {
    Degrees pitch = 0.0;    // Pitch angle in degrees
    Degrees roll = 0.0;     // Roll angle in degrees
    Degrees yaw = 0.0;      // Yaw angle in degrees
};

/**
 * @brief Aircraft state including attitude, angular rates, accelerations, position, and velocity
 */
struct AircraftState {
    Attitude attitude;                  // Current aircraft attitude
    DegreesPerSecond pitch_rate = 0.0;  // Pitch rate in degrees per second
    DegreesPerSecond roll_rate = 0.0;   // Roll rate in degrees per second
    DegreesPerSecond yaw_rate = 0.0;    // Yaw rate in degrees per second
    double nx = 0.0;                    // Acceleration in x-axis (g)
    double ny = 0.0;                    // Acceleration in y-axis (g)
    double nz = 0.0;                    // Acceleration in z-axis (g)
    Knots airspeed = 0.0;               // Indicated airspeed in knots
    Feet altitude = 0.0;                // Barometric altitude in feet
    Degrees angle_of_attack = 0.0;      // Angle of attack in degrees
    Degrees sideslip_angle = 0.0;       // Sideslip angle in degrees
    
    // Enhanced state for advanced fault detection and Kalman filtering
    double position_x = 0.0;            // Position in body x-axis (meters)
    double position_y = 0.0;            // Position in body y-axis (meters)
    double position_z = 0.0;            // Position in body z-axis (meters) 
    double velocity_x = 0.0;            // Velocity in body x-axis (m/s)
    double velocity_y = 0.0;            // Velocity in body y-axis (m/s)
    double velocity_z = 0.0;            // Velocity in body z-axis (m/s)
};

/**
 * @brief Control surface commands from the flight control system
 */
struct ControlCommands {
    double elevator = 0.0;   // Elevator command (-1.0 to 1.0)
    double aileron = 0.0;    // Aileron command (-1.0 to 1.0)
    double rudder = 0.0;     // Rudder command (-1.0 to 1.0)
    double throttle = 0.0;   // Throttle command (0.0 to 1.0)
};

/**
 * @brief Sensor data structure including flags for validity
 */
struct SensorData {
    AircraftState state;     // Current aircraft state from sensors
    bool airspeed_valid = false;
    bool altitude_valid = false;
    bool attitude_valid = false;
    bool aoa_valid = false;
    bool rates_valid = false;
    bool gps_valid = false;
    TimePoint timestamp = std::chrono::steady_clock::now(); // Timestamp when data was acquired
};

/**
 * @brief Status code for function returns
 */
enum class StatusCode {
    OK,
    ERROR_GENERAL,
    ERROR_TIMEOUT,
    ERROR_INVALID_PARAMETER,
    ERROR_HARDWARE_FAILURE,
    ERROR_SENSOR_FAILURE,
    ERROR_NOT_INITIALIZED,
    ERROR_NOT_SUPPORTED,
    ERROR_TIMING_VIOLATION,       // Timing constraint violation (DO-178C compliance)
    ERROR_TOO_FREQUENT,           // Request rate limiting violation
    ERROR_INSUFFICIENT_REDUNDANCY, // Insufficient sensor redundancy for safe operation
    ERROR_SELF_TEST_FAILURE,      // Built-in self-test failure
    ERROR_ALREADY_EXISTS,         // Resource already exists
    ERROR_NOT_FOUND,              // Resource not found
    
    // Additional status codes for Flight Envelope Protection
    LIMIT_EXCEEDED,               // Flight envelope limit exceeded
    WARNING,                      // Warning condition detected
    
    // Aliases for consistency with FEP implementation
    SELF_TEST_FAILED = ERROR_SELF_TEST_FAILURE,
    INVALID_PARAMETER = ERROR_INVALID_PARAMETER,
    ALREADY_EXISTS = ERROR_ALREADY_EXISTS,
    NOT_FOUND = ERROR_NOT_FOUND
};

} // namespace ap

#endif // AP_TYPES_H