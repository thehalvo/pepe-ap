#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "sensor_interface.h"
#include "data_fusion.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

using namespace ap;

/**
 * @brief Main entry point for the Autopilot System
 * 
 * This is a simple demonstration program that creates all the main components
 * and shows how they would interact in a real system.
 */
int main(int argc, char** argv) {
    std::cout << "Autopilot System - Starting up..." << std::endl;
    
    // Load aircraft configuration
    std::cout << "Loading aircraft configuration..." << std::endl;
    AircraftType selected_type = AircraftType::GENERIC_NARROW_BODY;
    
    // Parse command line arguments for aircraft type
    if (argc > 1) {
        std::string arg = argv[1];
        if (arg == "wide_body") {
            selected_type = AircraftType::GENERIC_WIDE_BODY;
            std::cout << "Selected aircraft type: Generic Wide Body" << std::endl;
        } else if (arg == "regional") {
            selected_type = AircraftType::GENERIC_REGIONAL;
            std::cout << "Selected aircraft type: Generic Regional Jet" << std::endl;
        } else if (arg == "business") {
            selected_type = AircraftType::GENERIC_BUSINESS;
            std::cout << "Selected aircraft type: Generic Business Jet" << std::endl;
        } else if (arg == "commuter") {
            selected_type = AircraftType::GENERIC_COMMUTER;
            std::cout << "Selected aircraft type: Generic Commuter Aircraft" << std::endl;
        } else {
            std::cout << "Selected aircraft type: Generic Narrow Body (default)" << std::endl;
        }
    } else {
        std::cout << "No aircraft type specified, using Generic Narrow Body (default)" << std::endl;
    }
    
    auto& config_manager = AircraftConfigurationManager::getInstance();
    config_manager.loadConfiguration(selected_type);
    const auto& aircraft_config = config_manager.getConfiguration();
    
    std::cout << "Aircraft: " << aircraft_config.name << " (ID: " << aircraft_config.aircraft_id << ")" << std::endl;
    
    // Create components
    std::cout << "Creating system components..." << std::endl;
    
    // Create sensor interface
    auto sensor_interface = std::make_unique<SensorInterface>();
    
    // Create data fusion manager
    auto data_fusion = std::make_unique<DataFusionManager>();
    
    // Create flight envelope protection
    auto fep = createFEP(aircraft_config);
    
    // Create stall protection system
    auto sps = createSPS(aircraft_config);
    
    // Create autopilot flight director
    auto afdm = std::make_unique<AutopilotFlightDirector>(aircraft_config);
    
    // Create flight control computer
    auto fcc = std::make_unique<FlightControlComputer>(aircraft_config);
    
    // Initialize components
    std::cout << "Initializing components..." << std::endl;
    
    if (sensor_interface->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize sensor interface" << std::endl;
        return 1;
    }
    
    if (data_fusion->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize data fusion" << std::endl;
        return 1;
    }
    
    if (fep->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize flight envelope protection" << std::endl;
        return 1;
    }
    
    if (sps->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize stall protection system" << std::endl;
        return 1;
    }
    
    if (afdm->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize autopilot flight director" << std::endl;
        return 1;
    }
    
    if (fcc->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize flight control computer" << std::endl;
        return 1;
    }
    
    // Start the FCC
    if (fcc->start() != StatusCode::OK) {
        std::cerr << "Failed to start flight control computer" << std::endl;
        return 1;
    }
    
    std::cout << "All components initialized and started successfully." << std::endl;
    std::cout << "Autopilot System is now running..." << std::endl;
    
    // In a real implementation, this would be an event loop processing
    // sensor data, control commands, etc. For this example, we'll just
    // simulate a few updates and then exit.
    
    // Simulate main loop
    for (int i = 0; i < 10; ++i) {
        std::cout << "\nUpdate cycle " << (i + 1) << ":" << std::endl;
        
        // Simulate sensor update (in a real system, this would read from hardware)
        SensorData sensor_data;
        sensor_data.airspeed_valid = true;
        sensor_data.altitude_valid = true;
        sensor_data.attitude_valid = true;
        sensor_data.aoa_valid = true;
        sensor_data.rates_valid = true;
        
        // Set some sample values - adjusted based on aircraft type
        sensor_data.state.airspeed = aircraft_config.envelope_limits.min_speed_knots.soft_limit * 1.5 + i;  // Knots
        sensor_data.state.altitude = 10000.0;                    // Feet
        sensor_data.state.attitude.pitch = 5.0;                  // Degrees
        sensor_data.state.attitude.roll = 0.0;                   // Degrees
        sensor_data.state.attitude.yaw = 90.0;                   // Degrees
        sensor_data.state.angle_of_attack = 5.0 + i * 0.5;       // Degrees
        sensor_data.state.sideslip_angle = 0.0;                  // Degrees
        sensor_data.state.pitch_rate = 0.0;                      // Degrees/sec
        sensor_data.state.roll_rate = 0.0;                       // Degrees/sec
        sensor_data.state.yaw_rate = 0.0;                        // Degrees/sec
        sensor_data.state.nx = 0.0;                              // g
        sensor_data.state.ny = 0.0;                              // g
        sensor_data.state.nz = 1.0;                              // g
        
        // Print aircraft type specific information
        if (i == 0) {
            std::cout << "\nAircraft Configuration Information:" << std::endl;
            std::cout << "  Type: " << aircraft_config.name << std::endl;
            std::cout << "  Cruise Speed: ~" << aircraft_config.envelope_limits.min_speed_knots.soft_limit * 1.5 << " knots" << std::endl;
            std::cout << "  Min Speed: " << aircraft_config.envelope_limits.min_speed_knots.soft_limit << " knots (soft), " 
                     << aircraft_config.envelope_limits.min_speed_knots.hard_limit << " knots (hard)" << std::endl;
            std::cout << "  Max Speed: " << aircraft_config.envelope_limits.max_speed_knots.soft_limit << " knots (soft), " 
                     << aircraft_config.envelope_limits.max_speed_knots.hard_limit << " knots (hard)" << std::endl;
            std::cout << "  Stall AoA: " << aircraft_config.stall_params.base_stall_aoa_deg << " degrees" << std::endl;
            std::cout << "  Max Bank Angle: " << aircraft_config.envelope_limits.max_bank_angle_deg.soft_limit << " degrees" << std::endl;
        }
        
        // Update sensor interface
        sensor_interface->update();
        
        // In a real system, the sensor_interface would provide real sensor data
        // For this simulation, we're providing simulated data directly
        
        // Update data fusion
        data_fusion->update(sensor_data);
        
        // Get fused aircraft state
        AircraftState fused_state = data_fusion->getFusedState();
        
        // Update flight envelope protection
        fep->update(fused_state);
        
        // Update stall protection system
        sps->update(fused_state);
        
        // Create simulated pilot input
        ControlCommands pilot_input;
        pilot_input.elevator = -0.1;  // Slight pull back
        pilot_input.aileron = 0.0;    // Wings level
        pilot_input.rudder = 0.0;     // Neutral rudder
        pilot_input.throttle = 0.7;   // 70% throttle
        
        // Update flight director
        afdm->processInputs(fused_state, pilot_input);
        
        // Update FCC with sensor data
        fcc->updateSensorData(sensor_data);
        
        // Get current control commands from FCC
        ControlCommands commands = fcc->getControlCommands();
        
        // Apply flight envelope protection
        commands = fep->protectCommands(commands);
        
        // Apply stall protection
        commands = sps->protectCommands(commands);
        
        // Display current status
        std::cout << "Airspeed: " << fused_state.airspeed << " knots" << std::endl;
        std::cout << "Altitude: " << fused_state.altitude << " feet" << std::endl;
        std::cout << "AoA: " << fused_state.angle_of_attack << " degrees" << std::endl;
        
        std::cout << "Stall Protection State: ";
        switch (sps->getState()) {
            case StallProtectionState::NORMAL:
                std::cout << "NORMAL" << std::endl;
                break;
            case StallProtectionState::APPROACHING_STALL:
                std::cout << "APPROACHING STALL" << std::endl;
                break;
            case StallProtectionState::STALL_WARNING:
                std::cout << "STALL WARNING" << std::endl;
                break;
            case StallProtectionState::STALL_PROTECTION:
                std::cout << "STALL PROTECTION" << std::endl;
                break;
            case StallProtectionState::STALLED:
                std::cout << "STALLED" << std::endl;
                break;
        }
        
        std::cout << "Control Commands:" << std::endl;
        std::cout << "  Elevator: " << commands.elevator << std::endl;
        std::cout << "  Aileron: " << commands.aileron << std::endl;
        std::cout << "  Rudder: " << commands.rudder << std::endl;
        std::cout << "  Throttle: " << commands.throttle << std::endl;
        
        // In a real system, commands would be sent to actuators
        
        // Short delay to simulate update rate
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    // Stop the FCC
    fcc->stop();
    
    std::cout << "\nAutopilot System shutting down..." << std::endl;
    
    return 0;
}