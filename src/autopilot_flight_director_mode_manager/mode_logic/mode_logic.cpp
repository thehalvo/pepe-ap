#include "autopilot_flight_director.h"
#include <cmath>
#include <iostream>

namespace ap {

ModeLogic::ModeLogic(const AircraftConfiguration& config) 
    : aircraft_config_(config) {
    // Constructor initializes aircraft configuration
}

StatusCode ModeLogic::initialize() {
    // Nothing to initialize for now
    return StatusCode::OK;
}

ControlCommands ModeLogic::generateCommands(const AircraftState& state, AutopilotMode mode, double target_value) {
    // Check if the state is valid for this mode
    if (!isStateValidForMode(state, mode)) {
        // If state is not valid, return neutral commands
        std::cerr << "Warning: State not valid for mode " << static_cast<int>(mode) << std::endl;
        return ControlCommands{};
    }
    
    // Generate commands based on the active mode
    switch (mode) {
        case AutopilotMode::ALTITUDE_HOLD:
            return generateAltitudeHoldCommands(state, target_value);
            
        case AutopilotMode::HEADING_HOLD:
            return generateHeadingHoldCommands(state, target_value);
            
        case AutopilotMode::APPROACH:
            return generateApproachCommands(state, target_value);
            
        case AutopilotMode::GO_AROUND:
            return generateGoAroundCommands(state, target_value);
            
        case AutopilotMode::CLIMB:
            return generateClimbCommands(state, target_value);
            
        case AutopilotMode::DESCENT:
            return generateDescentCommands(state, target_value);
            
        case AutopilotMode::LNAV:
            return generateLNAVCommands(state, target_value);
            
        case AutopilotMode::VNAV:
            return generateVNAVCommands(state, target_value);
            
        case AutopilotMode::LNAV_VNAV:
            return generateLNAVVNAVCommands(state, target_value);
            
        case AutopilotMode::APPROACH_LNAV:
            return generateApproachLNAVCommands(state, target_value);
            
        case AutopilotMode::APPROACH_VNAV:
            return generateApproachVNAVCommands(state, target_value);
            
        case AutopilotMode::NONE:
        default:
            // No autopilot mode active, return neutral commands
            return ControlCommands{};
    }
}

bool ModeLogic::isStateValidForMode(const AircraftState& state, AutopilotMode mode) const {
    // Check common validity conditions for all modes
    if (state.airspeed < 60.0) {
        // Airspeed too low for autopilot
        return false;
    }
    
    // Check mode-specific conditions
    switch (mode) {
        case AutopilotMode::ALTITUDE_HOLD:
            // Valid if current altitude is within reasonable range
            // and attitude is not extreme
            return (state.altitude > 500.0 && 
                    std::abs(state.attitude.pitch) < 20.0 && 
                    std::abs(state.attitude.roll) < 30.0);
            
        case AutopilotMode::HEADING_HOLD:
            // Valid if not in extreme attitude
            return (std::abs(state.attitude.pitch) < 20.0 && 
                    std::abs(state.attitude.roll) < 30.0);
            
        case AutopilotMode::APPROACH:
            // Valid if in appropriate altitude range and attitude
            return (state.altitude < 3000.0 && 
                    state.altitude > 100.0 && 
                    std::abs(state.attitude.pitch) < 15.0 && 
                    std::abs(state.attitude.roll) < 25.0);
            
        case AutopilotMode::GO_AROUND:
            // Valid in most conditions except extreme attitudes
            return (std::abs(state.attitude.pitch) < 25.0 && 
                    std::abs(state.attitude.roll) < 35.0);
            
        case AutopilotMode::CLIMB:
            // Valid if not in extreme attitude and above minimum altitude
            return (state.altitude > 400.0 && 
                    std::abs(state.attitude.pitch) < 25.0 && 
                    std::abs(state.attitude.roll) < 30.0);
            
        case AutopilotMode::DESCENT:
            // Valid if not in extreme attitude and above minimum altitude
            return (state.altitude > 500.0 && 
                    std::abs(state.attitude.pitch) < 20.0 && 
                    std::abs(state.attitude.roll) < 30.0);
            
        case AutopilotMode::LNAV:
        case AutopilotMode::LNAV_VNAV:
        case AutopilotMode::APPROACH_LNAV:
            // LNAV modes require stable attitude and sufficient altitude
            return (state.altitude > 200.0 && 
                    std::abs(state.attitude.pitch) < 20.0 && 
                    std::abs(state.attitude.roll) < 30.0);
            
        case AutopilotMode::VNAV:
        case AutopilotMode::APPROACH_VNAV:
            // VNAV modes require stable attitude and sufficient altitude
            return (state.altitude > 200.0 && 
                    std::abs(state.attitude.pitch) < 25.0 && 
                    std::abs(state.attitude.roll) < 30.0);
            
        case AutopilotMode::NONE:
        default:
            // NONE mode is always valid
            return true;
    }
}

ControlCommands ModeLogic::generateAltitudeHoldCommands(const AircraftState& state, double target_altitude) {
    ControlCommands commands;
    
    // For altitude hold, we'll set a target pitch based on altitude error
    double altitude_error = target_altitude - state.altitude;
    
    // Simple proportional control for pitch
    // Positive error means we're below target, so pitch up
    double target_pitch = 0.03 * altitude_error;
    
    // Limit target pitch to reasonable range
    target_pitch = std::max(-10.0, std::min(10.0, target_pitch));
    
    // Set elevator command to achieve target pitch
    // This is a simplified calculation; a real implementation would be more complex
    commands.elevator = 0.05 * (target_pitch - state.attitude.pitch);
    
    // Limit elevator command to valid range [-1.0, 1.0]
    commands.elevator = std::max(-1.0, std::min(1.0, commands.elevator));
    
    // For altitude hold, we typically also want wings level
    // Set aileron command to level the wings
    commands.aileron = -0.1 * state.attitude.roll;
    
    // Limit aileron command to valid range [-1.0, 1.0]
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    // Set rudder to maintain coordinated flight
    // This is a simplified calculation; a real implementation would use yaw rate and sideslip
    commands.rudder = -0.1 * state.sideslip_angle;
    
    // Limit rudder command to valid range [-1.0, 1.0]
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    // Autopilot doesn't control throttle directly in this implementation
    commands.throttle = 0.0;
    
    return commands;
}

ControlCommands ModeLogic::generateHeadingHoldCommands(const AircraftState& state, double target_heading) {
    ControlCommands commands;
    
    // Calculate heading error (handling wrap-around at 360 degrees)
    double heading_error = target_heading - state.attitude.yaw;
    
    // Normalize to [-180, 180] range
    if (heading_error > 180.0) {
        heading_error -= 360.0;
    } else if (heading_error < -180.0) {
        heading_error += 360.0;
    }
    
    // Calculate target bank angle based on heading error
    // Positive heading error means we need to turn right (positive bank)
    double target_bank = 0.5 * heading_error;
    
    // Limit bank angle to reasonable range
    target_bank = std::max(-25.0, std::min(25.0, target_bank));
    
    // Set aileron command to achieve target bank
    commands.aileron = 0.1 * (target_bank - state.attitude.roll);
    
    // Limit aileron command to valid range [-1.0, 1.0]
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    // Set rudder to maintain coordinated flight
    commands.rudder = 0.1 * (0.0 - state.sideslip_angle);
    
    // Limit rudder command to valid range [-1.0, 1.0]
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    // Heading hold doesn't control pitch directly
    commands.elevator = 0.0;
    
    // Autopilot doesn't control throttle directly in this implementation
    commands.throttle = 0.0;
    
    return commands;
}

ControlCommands ModeLogic::generateApproachCommands(const AircraftState& state, double target_value) {
    ControlCommands commands;
    
    // For approach mode, we want to follow a glide slope (typically 3 degrees)
    double target_pitch = -3.0; // 3 degrees nose down for approach
    
    // Set elevator command to achieve target pitch
    commands.elevator = 0.1 * (target_pitch - state.attitude.pitch);
    
    // Limit elevator command to valid range [-1.0, 1.0]
    commands.elevator = std::max(-1.0, std::min(1.0, commands.elevator));
    
    // For lateral control, we would typically follow a localizer signal
    // In this simplified implementation, we'll just maintain wings level
    commands.aileron = -0.1 * state.attitude.roll;
    
    // Limit aileron command to valid range [-1.0, 1.0]
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    // Set rudder to maintain coordinated flight
    commands.rudder = -0.1 * state.sideslip_angle;
    
    // Limit rudder command to valid range [-1.0, 1.0]
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    // Autopilot doesn't control throttle directly in this implementation
    commands.throttle = 0.0;
    
    return commands;
}

ControlCommands ModeLogic::generateGoAroundCommands(const AircraftState& state, double target_value) {
    ControlCommands commands;
    
    // For go-around, we want positive pitch to climb
    double target_pitch = 10.0; // 10 degrees nose up for go-around
    
    // Set elevator command to achieve target pitch
    commands.elevator = 0.2 * (target_pitch - state.attitude.pitch);
    
    // Limit elevator command to valid range [-1.0, 1.0]
    commands.elevator = std::max(-1.0, std::min(1.0, commands.elevator));
    
    // For lateral control, we want wings level during go-around
    commands.aileron = -0.2 * state.attitude.roll;
    
    // Limit aileron command to valid range [-1.0, 1.0]
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    // Set rudder to maintain coordinated flight
    commands.rudder = -0.1 * state.sideslip_angle;
    
    // Limit rudder command to valid range [-1.0, 1.0]
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    // Autopilot doesn't control throttle directly in this implementation
    commands.throttle = 0.0;
    
    return commands;
}

ControlCommands ModeLogic::generateClimbCommands(const AircraftState& state, double target_vertical_speed) {
    ControlCommands commands;
    
    // For climb mode, we want a positive pitch based on the target vertical speed
    // Target vertical speed is in feet per minute
    
    // Convert desired vertical speed to a pitch angle
    // This is a simplified calculation; a real implementation would be more complex
    double target_pitch = 0.01 * target_vertical_speed;
    
    // Limit target pitch to reasonable range for climb
    target_pitch = std::max(0.0, std::min(15.0, target_pitch));
    
    // Set elevator command to achieve target pitch
    commands.elevator = 0.1 * (target_pitch - state.attitude.pitch);
    
    // Limit elevator command to valid range [-1.0, 1.0]
    commands.elevator = std::max(-1.0, std::min(1.0, commands.elevator));
    
    // For lateral control, we want wings level unless heading hold is also active
    commands.aileron = -0.1 * state.attitude.roll;
    
    // Limit aileron command to valid range [-1.0, 1.0]
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    // Set rudder to maintain coordinated flight
    commands.rudder = -0.1 * state.sideslip_angle;
    
    // Limit rudder command to valid range [-1.0, 1.0]
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    // Autopilot doesn't control throttle directly in this implementation
    commands.throttle = 0.0;
    
    return commands;
}

ControlCommands ModeLogic::generateDescentCommands(const AircraftState& state, double target_vertical_speed) {
    ControlCommands commands;
    
    // For descent mode, we want a negative pitch based on the target vertical speed
    // Target vertical speed is in feet per minute (negative for descent)
    
    // Convert desired vertical speed to a pitch angle
    // This is a simplified calculation; a real implementation would be more complex
    double target_pitch = 0.01 * target_vertical_speed;
    
    // Limit target pitch to reasonable range for descent
    target_pitch = std::max(-10.0, std::min(0.0, target_pitch));
    
    // Set elevator command to achieve target pitch
    commands.elevator = 0.1 * (target_pitch - state.attitude.pitch);
    
    // Limit elevator command to valid range [-1.0, 1.0]
    commands.elevator = std::max(-1.0, std::min(1.0, commands.elevator));
    
    // For lateral control, we want wings level unless heading hold is also active
    commands.aileron = -0.1 * state.attitude.roll;
    
    // Limit aileron command to valid range [-1.0, 1.0]
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    // Set rudder to maintain coordinated flight
    commands.rudder = -0.1 * state.sideslip_angle;
    
    // Limit rudder command to valid range [-1.0, 1.0]
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    // Autopilot doesn't control throttle directly in this implementation
    commands.throttle = 0.0;
    
    return commands;
}

ControlCommands ModeLogic::generateLNAVCommands(const AircraftState& state, double target_heading) {
    ControlCommands commands;
    
    // LNAV mode provides lateral navigation guidance from FMS
    // The target_heading parameter comes from FMS lateral guidance
    
    // Calculate heading error (handling wrap-around at 360 degrees)
    double heading_error = target_heading - state.attitude.yaw;
    
    // Normalize to [-180, 180] range
    while (heading_error > 180.0) heading_error -= 360.0;
    while (heading_error < -180.0) heading_error += 360.0;
    
    // Calculate target bank angle based on heading error
    // More aggressive turning for LNAV to follow flight plan precisely
    double target_bank = 0.8 * heading_error;
    
    // Limit bank angle to reasonable range for LNAV
    target_bank = std::max(-30.0, std::min(30.0, target_bank));
    
    // Set aileron command to achieve target bank
    commands.aileron = 0.15 * (target_bank - state.attitude.roll);
    
    // Limit aileron command to valid range [-1.0, 1.0]
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    // Set rudder to maintain coordinated flight during turns
    commands.rudder = 0.1 * (0.0 - state.sideslip_angle);
    
    // Limit rudder command to valid range [-1.0, 1.0]
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    // LNAV doesn't control pitch - that's handled by altitude hold or VNAV
    commands.elevator = 0.0;
    
    // LNAV doesn't control throttle
    commands.throttle = 0.0;
    
    return commands;
}

ControlCommands ModeLogic::generateVNAVCommands(const AircraftState& state, double target_altitude) {
    ControlCommands commands;
    
    // VNAV mode provides vertical navigation guidance from FMS
    // Similar to altitude hold but with FMS-computed target altitude
    
    double altitude_error = target_altitude - state.altitude;
    
    // More precise control for VNAV to follow vertical flight plan
    double target_pitch = 0.04 * altitude_error;
    
    // Limit target pitch to reasonable range for VNAV
    target_pitch = std::max(-8.0, std::min(8.0, target_pitch));
    
    // Set elevator command to achieve target pitch
    commands.elevator = 0.08 * (target_pitch - state.attitude.pitch);
    
    // Limit elevator command to valid range [-1.0, 1.0]
    commands.elevator = std::max(-1.0, std::min(1.0, commands.elevator));
    
    // VNAV maintains wings level unless LNAV is also active
    commands.aileron = -0.1 * state.attitude.roll;
    
    // Limit aileron command to valid range [-1.0, 1.0]
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    // Set rudder to maintain coordinated flight
    commands.rudder = -0.1 * state.sideslip_angle;
    
    // Limit rudder command to valid range [-1.0, 1.0]
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    // VNAV doesn't control throttle directly
    commands.throttle = 0.0;
    
    return commands;
}

ControlCommands ModeLogic::generateLNAVVNAVCommands(const AircraftState& state, double target_value) {
    ControlCommands commands;
    
    // Combined LNAV/VNAV mode - this would typically receive both lateral and vertical targets
    // For this implementation, we'll use a combined approach
    // In practice, the FMS would provide separate lateral and vertical guidance
    
    // This is a simplified implementation that combines heading and altitude targets
    // Real implementation would have separate FMS interface providing both targets
    
    // Use heading component for lateral guidance (assuming target_value encodes both)
    // In real implementation, this would come from FMSInterface lateral guidance
    double target_heading = std::fmod(target_value, 360.0); // Extract heading component
    
    // Calculate heading error for lateral control
    double heading_error = target_heading - state.attitude.yaw;
    while (heading_error > 180.0) heading_error -= 360.0;
    while (heading_error < -180.0) heading_error += 360.0;
    
    // Calculate target bank angle
    double target_bank = 0.8 * heading_error;
    target_bank = std::max(-30.0, std::min(30.0, target_bank));
    
    // Set aileron command for lateral guidance
    commands.aileron = 0.15 * (target_bank - state.attitude.roll);
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    // For vertical guidance, use altitude component
    // In real implementation, this would come from FMSInterface vertical guidance
    double target_altitude = 10000.0; // Default cruise altitude - would come from FMS
    double altitude_error = target_altitude - state.altitude;
    double target_pitch = 0.04 * altitude_error;
    target_pitch = std::max(-8.0, std::min(8.0, target_pitch));
    
    // Set elevator command for vertical guidance
    commands.elevator = 0.08 * (target_pitch - state.attitude.pitch);
    commands.elevator = std::max(-1.0, std::min(1.0, commands.elevator));
    
    // Set rudder to maintain coordinated flight
    commands.rudder = 0.1 * (0.0 - state.sideslip_angle);
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    // LNAV/VNAV doesn't control throttle directly
    commands.throttle = 0.0;
    
    return commands;
}

ControlCommands ModeLogic::generateApproachLNAVCommands(const AircraftState& state, double target_heading) {
    ControlCommands commands;
    
    // Approach LNAV mode - lateral guidance for approach phase
    // More precise than normal LNAV due to approach requirements
    
    // Calculate heading error
    double heading_error = target_heading - state.attitude.yaw;
    while (heading_error > 180.0) heading_error -= 360.0;
    while (heading_error < -180.0) heading_error += 360.0;
    
    // More conservative bank angles for approach
    double target_bank = 0.6 * heading_error;
    target_bank = std::max(-20.0, std::min(20.0, target_bank));
    
    // More aggressive control response for approach precision
    commands.aileron = 0.2 * (target_bank - state.attitude.roll);
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    // Set rudder to maintain coordinated flight
    commands.rudder = 0.15 * (0.0 - state.sideslip_angle);
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    // Approach LNAV doesn't control pitch
    commands.elevator = 0.0;
    
    // Approach LNAV doesn't control throttle
    commands.throttle = 0.0;
    
    return commands;
}

ControlCommands ModeLogic::generateApproachVNAVCommands(const AircraftState& state, double target_altitude) {
    ControlCommands commands;
    
    // Approach VNAV mode - vertical guidance for approach phase
    // Follows glideslope or FMS vertical path for approach
    
    double altitude_error = target_altitude - state.altitude;
    
    // More aggressive control for approach precision
    double target_pitch = 0.06 * altitude_error;
    
    // More restrictive pitch limits for approach
    target_pitch = std::max(-6.0, std::min(3.0, target_pitch));
    
    // More aggressive pitch control for approach
    commands.elevator = 0.12 * (target_pitch - state.attitude.pitch);
    commands.elevator = std::max(-1.0, std::min(1.0, commands.elevator));
    
    // Approach VNAV maintains wings level unless approach LNAV is active
    commands.aileron = -0.15 * state.attitude.roll;
    commands.aileron = std::max(-1.0, std::min(1.0, commands.aileron));
    
    // More aggressive rudder control for approach
    commands.rudder = -0.15 * state.sideslip_angle;
    commands.rudder = std::max(-1.0, std::min(1.0, commands.rudder));
    
    // Approach VNAV doesn't control throttle directly
    commands.throttle = 0.0;
    
    return commands;
}

} // namespace ap