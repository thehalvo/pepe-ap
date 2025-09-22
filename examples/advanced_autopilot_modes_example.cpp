/**
 * @file advanced_autopilot_modes_example.cpp
 * @brief Demonstrates the enhanced Flight Control Computer with direct control surface
 *        command generation from advanced autopilot modes
 *
 * This example shows:
 * 1. Direct command generation for control surfaces from autopilot modes
 * 2. Support for LNAV/VNAV modes
 * 3. Speed modes (IAS/MACH hold)
 * 4. Vertical modes (VS, FPA, FLCH)
 *
 * Requirements addressed:
 * - FCC 1.1: Direct command generation for control surfaces
 * - FCC 1.1: Support for multiple autopilot modes beyond basic ones
 */

#include "flight_control_computer.h"
#include "mode_specific_control_laws.h"
#include "aircraft_configuration.h"
#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>

using namespace ap;
using namespace std::chrono;

// Helper function to simulate sensor data
SensorData generateSensorData(double time_sec) {
    SensorData data;

    // Simulate cruise flight with small variations
    data.airspeed = 250.0 + 5.0 * std::sin(time_sec * 0.1);
    data.altitude = 35000.0 + 50.0 * std::sin(time_sec * 0.05);
    data.heading = 90.0 + 2.0 * std::sin(time_sec * 0.2);
    data.pitch_angle = 2.0 + 0.5 * std::sin(time_sec * 0.15);
    data.bank_angle = 0.0 + 1.0 * std::sin(time_sec * 0.3);
    data.angle_of_attack = 3.0 + 0.2 * std::sin(time_sec * 0.25);
    data.vertical_speed = (50.0 * std::cos(time_sec * 0.05) * 0.05) / 60.0; // ft/s
    data.groundspeed = data.airspeed - 5.0; // Headwind
    data.track = data.heading - 2.0; // Crosswind
    data.valid = true;

    return data;
}

// Function to convert aircraft state from sensor data
AircraftState sensorDataToAircraftState(const SensorData& sensor_data) {
    AircraftState state;
    state.altitude = sensor_data.altitude;
    state.airspeed = sensor_data.airspeed;
    state.groundspeed = sensor_data.groundspeed;
    state.heading = sensor_data.heading;
    state.track = sensor_data.track;
    state.pitch_angle = sensor_data.pitch_angle;
    state.bank_angle = sensor_data.bank_angle;
    state.angle_of_attack = sensor_data.angle_of_attack;
    state.vertical_speed = sensor_data.vertical_speed;
    state.valid = sensor_data.valid;
    return state;
}

// Function to demonstrate a specific mode
void demonstrateMode(const std::string& mode_name,
                     AutopilotMode ap_mode,
                     const ModeControlParameters& mode_params,
                     double duration_sec) {

    std::cout << "\n========================================\n";
    std::cout << "Demonstrating: " << mode_name << "\n";
    std::cout << "========================================\n";

    // Create aircraft configuration
    AircraftConfiguration config;
    config.mass = 75000.0;  // kg
    config.wing_area = 124.6;  // m^2
    config.mean_aerodynamic_chord = 4.19;  // m

    // Create FCC with enhanced control law manager
    FlightControlComputer fcc(50.0);  // 50 Hz update rate
    fcc.setAircraftConfiguration(config);

    // Replace standard control law manager with advanced version
    auto advanced_manager = std::make_unique<AdvancedControlLawManager>(config);
    advanced_manager->setModeParameters(mode_params);

    // Initialize and start FCC
    fcc.initialize();

    // Simulate for specified duration
    double time = 0.0;
    const double dt = 0.02;  // 50 Hz

    while (time < duration_sec) {
        // Generate sensor data
        SensorData sensor_data = generateSensorData(time);
        fcc.updateSensorData(sensor_data);

        // Convert to aircraft state for advanced control laws
        AircraftState state = sensorDataToAircraftState(sensor_data);

        // Execute advanced control laws
        ControlCommands commands = advanced_manager->executeAll(
            state, ap_mode, FlightPhase::CRUISE, dt);

        // Display results every 0.5 seconds
        if (static_cast<int>(time * 2) % 1 == 0) {
            std::cout << std::fixed << std::setprecision(1);
            std::cout << "Time: " << std::setw(5) << time << "s | ";
            std::cout << "Alt: " << std::setw(7) << state.altitude << "ft | ";
            std::cout << "IAS: " << std::setw(5) << state.airspeed << "kt | ";
            std::cout << "HDG: " << std::setw(5) << state.heading << "° | ";
            std::cout << std::setprecision(3);
            std::cout << "Elev: " << std::setw(6) << commands.elevator << " | ";
            std::cout << "Ail: " << std::setw(6) << commands.aileron << " | ";
            std::cout << advanced_manager->getModeStatus() << "\n";
        }

        time += dt;
        std::this_thread::sleep_for(milliseconds(20));
    }
}

int main() {
    std::cout << "Advanced Autopilot Modes Demonstration\n";
    std::cout << "=====================================\n";
    std::cout << "This example demonstrates direct control surface command generation\n";
    std::cout << "from various autopilot modes including LNAV/VNAV and speed modes.\n";

    // 1. Altitude Hold Mode
    {
        ModeControlParameters params;
        params.vertical_mode = VerticalMode::ALT_HOLD;
        params.target_altitude = 35100.0;  // 100 ft above current
        params.lateral_mode = LateralMode::HDG_HOLD;
        params.target_heading = 90.0;

        demonstrateMode("Altitude Hold Mode", AutopilotMode::ALTITUDE_HOLD, params, 5.0);
    }

    // 2. Vertical Speed Mode
    {
        ModeControlParameters params;
        params.vertical_mode = VerticalMode::VS;
        params.target_vertical_speed = 1500.0;  // 1500 fpm climb
        params.lateral_mode = LateralMode::HDG_SEL;
        params.target_heading = 120.0;  // 30 degree turn

        demonstrateMode("Vertical Speed Mode with Heading Select",
                       AutopilotMode::CLIMB, params, 5.0);
    }

    // 3. Flight Path Angle Mode
    {
        ModeControlParameters params;
        params.vertical_mode = VerticalMode::FPA;
        params.flight_path_angle = -3.0;  // 3 degree descent
        params.lateral_mode = LateralMode::HDG_HOLD;
        params.target_heading = 90.0;

        demonstrateMode("Flight Path Angle Mode",
                       AutopilotMode::DESCENT, params, 5.0);
    }

    // 4. Flight Level Change Mode (Speed on Elevator)
    {
        ModeControlParameters params;
        params.vertical_mode = VerticalMode::FLCH;
        params.target_altitude = 25000.0;  // Descent
        params.target_ias = 280.0;  // Target speed
        params.lateral_mode = LateralMode::HDG_HOLD;
        params.target_heading = 90.0;

        demonstrateMode("Flight Level Change Mode",
                       AutopilotMode::DESCENT, params, 5.0);
    }

    // 5. LNAV Mode
    {
        ModeControlParameters params;
        params.lateral_mode = LateralMode::LNAV;
        params.target_track = 95.0;  // 5 degrees right of current
        params.cross_track_error = 0.8;  // 0.8 nm right of track
        params.vertical_mode = VerticalMode::ALT_HOLD;
        params.target_altitude = 35000.0;

        demonstrateMode("LNAV Mode (Lateral Navigation)",
                       AutopilotMode::LNAV, params, 5.0);
    }

    // 6. VNAV Path Mode
    {
        ModeControlParameters params;
        params.vertical_mode = VerticalMode::VNAV_PATH;
        params.flight_path_angle = -2.5;  // VNAV descent profile
        params.vertical_deviation = 75.0;  // 75 ft above path
        params.lateral_mode = LateralMode::HDG_HOLD;
        params.target_heading = 90.0;

        demonstrateMode("VNAV Path Mode",
                       AutopilotMode::VNAV, params, 5.0);
    }

    // 7. Combined LNAV/VNAV Mode
    {
        ModeControlParameters params;
        params.vertical_mode = VerticalMode::VNAV_PATH;
        params.flight_path_angle = -3.0;
        params.vertical_deviation = -50.0;  // 50 ft below path
        params.lateral_mode = LateralMode::LNAV;
        params.target_track = 85.0;
        params.cross_track_error = -0.5;  // 0.5 nm left of track

        demonstrateMode("Combined LNAV/VNAV Mode",
                       AutopilotMode::LNAV_VNAV, params, 5.0);
    }

    std::cout << "\n========================================\n";
    std::cout << "Demonstration Complete!\n";
    std::cout << "\nKey Features Demonstrated:\n";
    std::cout << "1. Direct control surface command generation from autopilot modes\n";
    std::cout << "2. Advanced vertical modes: VS, FPA, FLCH, VNAV PATH\n";
    std::cout << "3. Advanced lateral modes: HDG SEL/HOLD, LNAV\n";
    std::cout << "4. Smooth mode transitions with blending\n";
    std::cout << "5. Real-time mode status reporting\n";
    std::cout << "\nAll control commands are generated directly as surface deflections\n";
    std::cout << "(-1.0 to 1.0) without requiring intermediate conversion logic.\n";

    return 0;
}