#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "sensor_interface.h"
#include "data_fusion.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "error_management.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <chrono>
#include <iostream>
#include <memory>
#include <thread>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <string>

using namespace ap;

// Function to print usage instructions
void printUsage(const char* programName) {
    std::cout << "Usage: " << programName << " [options]" << std::endl;
    std::cout << "Options:" << std::endl;
    std::cout << "  --aircraft=TYPE    Select aircraft type (wide_body, narrow_body, regional, business, commuter)" << std::endl;
    std::cout << "  --log-level=LEVEL  Set log level (trace, debug, info, notice, warning, error, critical)" << std::endl;
    std::cout << "  --log-file=PATH    Set log file path" << std::endl;
    std::cout << "  --help             Display this help message" << std::endl;
}

// Function to parse command line parameters
bool parseCommandLine(int argc, char** argv, AircraftType& aircraft_type, 
                     LogLevel& log_level, std::string& log_file) {
    // Default values
    aircraft_type = AircraftType::GENERIC_NARROW_BODY;
    log_level = LogLevel::INFO;
    log_file = "";
    
    for (int i = 1; i < argc; i++) {
        if (strncmp(argv[i], "--aircraft=", 11) == 0) {
            std::string type = argv[i] + 11;
            if (type == "wide_body") {
                aircraft_type = AircraftType::GENERIC_WIDE_BODY;
            } else if (type == "regional") {
                aircraft_type = AircraftType::GENERIC_REGIONAL;
            } else if (type == "business") {
                aircraft_type = AircraftType::GENERIC_BUSINESS;
            } else if (type == "commuter") {
                aircraft_type = AircraftType::GENERIC_COMMUTER;
            } else if (type == "narrow_body") {
                aircraft_type = AircraftType::GENERIC_NARROW_BODY;
            } else {
                std::cerr << "Unknown aircraft type: " << type << std::endl;
                return false;
            }
        } else if (strncmp(argv[i], "--log-level=", 12) == 0) {
            std::string level = argv[i] + 12;
            if (level == "trace") {
                log_level = LogLevel::TRACE;
            } else if (level == "debug") {
                log_level = LogLevel::DEBUG;
            } else if (level == "info") {
                log_level = LogLevel::INFO;
            } else if (level == "notice") {
                log_level = LogLevel::NOTICE;
            } else if (level == "warning") {
                log_level = LogLevel::WARNING;
            } else if (level == "error") {
                log_level = LogLevel::ERROR;
            } else if (level == "critical") {
                log_level = LogLevel::CRITICAL;
            } else {
                std::cerr << "Unknown log level: " << level << std::endl;
                return false;
            }
        } else if (strncmp(argv[i], "--log-file=", 11) == 0) {
            log_file = argv[i] + 11;
        } else if (strcmp(argv[i], "--help") == 0) {
            printUsage(argv[0]);
            exit(0);
        } else {
            std::cerr << "Unknown option: " << argv[i] << std::endl;
            printUsage(argv[0]);
            return false;
        }
    }
    
    return true;
}

/**
 * @brief Main entry point for Pepe Autopilot
 * 
 * This is a simple demonstration program that creates all the main components
 * and shows how they would interact in a real system.
 */
int main(int argc, char** argv) {
    // Parse command line arguments
    AircraftType selected_type;
    LogLevel log_level;
    std::string log_file;
    
    if (!parseCommandLine(argc, argv, selected_type, log_level, log_file)) {
        return 1;
    }
    
    // Initialize error manager
    ErrorManager::getInstance().initialize();
    
    // Initialize logger
    Logger::getInstance().initialize(log_level, LogLevel::DEBUG, log_file);
    
    AP_LOG_INFO(Subsystem::GENERAL, "Starting Pepe Autopilot...");
    
    // Register an error callback to automatically log errors
    ErrorManager::getInstance().registerErrorCallback(
        [](const ErrorInfo& error) {
            Logger::getInstance().logError(error);
        },
        ErrorSeverity::WARNING
    );
    
    // Load aircraft configuration
    AP_LOG_INFO(Subsystem::GENERAL, "Loading aircraft configuration...");
    
    auto& config_manager = AircraftConfigurationManager::getInstance();
    
    try {
        config_manager.loadConfiguration(selected_type);
    } catch (const std::exception& e) {
        AP_LOG_CRITICAL(Subsystem::GENERAL, 
                      "Failed to load aircraft configuration: " + std::string(e.what()));
        reportConfigError(ConfigErrors::CONFIG_LOAD_FAILED, ErrorSeverity::CRITICAL,
                        "Failed to load aircraft configuration: " + std::string(e.what()));
        return 1;
    }
    
    const auto& aircraft_config = config_manager.getConfiguration();
    
    AP_LOG_INFO(Subsystem::GENERAL, 
               "Aircraft: " + aircraft_config.name + 
               " (ID: " + aircraft_config.aircraft_id + ")");
    
    // Create components
    AP_LOG_INFO(Subsystem::GENERAL, "Creating system components...");
    
    try {
        // Create sensor interface
        auto sensor_interface = std::make_unique<SensorInterface>();
        
        // Create data fusion manager
        auto data_fusion = std::make_unique<DataFusionManager>();
        
        // Create flight envelope protection
        auto stick_shaker = std::make_shared<StickShaker>();
        auto fep = createFEP(aircraft_config, stick_shaker);
        
        // Create stall protection system
        auto sps = createSPS(aircraft_config, nullptr, stick_shaker);
        
        // Create autopilot flight director
        auto afdm = std::make_unique<AutopilotFlightDirector>(aircraft_config);
        
        // Create flight control computer
        auto fcc = std::make_unique<FlightControlComputer>(aircraft_config);
        
        // Initialize components
        AP_LOG_INFO(Subsystem::GENERAL, "Initializing components...");
        
        // Use a helper function to check component initialization
        auto initializeComponent = [](auto& component, const std::string& name) -> bool {
            AP_LOG_DEBUG(Subsystem::GENERAL, "Initializing " + name);
            
            StatusCode status = component->initialize();
            if (status != StatusCode::OK) {
                AP_LOG_CRITICAL(Subsystem::GENERAL, 
                              "Failed to initialize " + name);
                return false;
            }
            
            return true;
        };
        
        // Initialize all components
        if (!initializeComponent(sensor_interface, "sensor interface") ||
            !initializeComponent(data_fusion, "data fusion") ||
            !initializeComponent(fep, "flight envelope protection") ||
            !initializeComponent(sps, "stall protection system") ||
            !initializeComponent(afdm, "autopilot flight director") ||
            !initializeComponent(fcc, "flight control computer")) {
            
            AP_LOG_CRITICAL(Subsystem::GENERAL, 
                          "Component initialization failed, aborting startup");
            return 1;
        }
        
        // Start the FCC
        if (fcc->start() != StatusCode::OK) {
            AP_LOG_CRITICAL(Subsystem::GENERAL, 
                          "Failed to start flight control computer");
            return 1;
        }
        
        AP_LOG_INFO(Subsystem::GENERAL, 
                  "All components initialized and started successfully.");
        AP_LOG_INFO(Subsystem::GENERAL, "Pepe Autopilot is now running...");
        
        // In a real implementation, this would be an event loop processing
        // sensor data, control commands, etc. For this example, we'll just
        // simulate a few updates and then exit.
        
        // Simulate main loop
        for (int i = 0; i < 10; ++i) {
            AP_LOG_INFO(Subsystem::GENERAL, "Update cycle " + std::to_string(i + 1));
            
            // Create a context for this update cycle
            AP_LOG_WITH_CONTEXT("cycle", std::to_string(i + 1));
            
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
                AP_LOG_INFO(Subsystem::GENERAL, "Aircraft Configuration Information:");
                AP_LOG_INFO(Subsystem::GENERAL, "  Type: " + aircraft_config.name);
                AP_LOG_INFO(Subsystem::GENERAL, "  Cruise Speed: ~" + 
                           std::to_string(aircraft_config.envelope_limits.min_speed_knots.soft_limit * 1.5) + " knots");
                AP_LOG_INFO(Subsystem::GENERAL, "  Min Speed: " + 
                           std::to_string(aircraft_config.envelope_limits.min_speed_knots.soft_limit) + " knots (soft), " + 
                           std::to_string(aircraft_config.envelope_limits.min_speed_knots.hard_limit) + " knots (hard)");
                AP_LOG_INFO(Subsystem::GENERAL, "  Max Speed: " + 
                           std::to_string(aircraft_config.envelope_limits.max_speed_knots.soft_limit) + " knots (soft), " + 
                           std::to_string(aircraft_config.envelope_limits.max_speed_knots.hard_limit) + " knots (hard)");
                AP_LOG_INFO(Subsystem::GENERAL, "  Stall AoA: " + 
                           std::to_string(aircraft_config.stall_params.base_stall_aoa_deg) + " degrees");
                AP_LOG_INFO(Subsystem::GENERAL, "  Max Bank Angle: " + 
                           std::to_string(aircraft_config.envelope_limits.max_bank_angle_deg.soft_limit) + " degrees");
            }
            
            // Update sensor interface
            StatusCode status = sensor_interface->update();
            if (status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::GENERAL, "Sensor interface update failed");
            }
            
            // In a real system, the sensor_interface would provide real sensor data
            // For this simulation, we're providing simulated data directly
            
            // Update data fusion
            status = data_fusion->update(sensor_data);
            if (status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::GENERAL, "Data fusion update failed");
            }
            
            // Get fused aircraft state
            AircraftState fused_state = data_fusion->getFusedState();
            
            // Update flight envelope protection
            status = fep->update(fused_state);
            if (status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::GENERAL, "Flight envelope protection update failed");
            }
            
            // Update stall protection system
            status = sps->update(fused_state);
            if (status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::GENERAL, "Stall protection system update failed");
            }
            
            // Create simulated pilot input
            ControlCommands pilot_input;
            pilot_input.elevator = -0.1;  // Slight pull back
            pilot_input.aileron = 0.0;    // Wings level
            pilot_input.rudder = 0.0;     // Neutral rudder
            pilot_input.throttle = 0.7;   // 70% throttle
            
            // Update flight director
            status = afdm->processInputs(fused_state, pilot_input);
            if (status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::GENERAL, "Autopilot flight director update failed");
            }
            
            // Update FCC with sensor data
            status = fcc->updateSensorData(sensor_data);
            if (status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::GENERAL, "FCC sensor data update failed");
            }
            
            // Get current control commands from FCC
            ControlCommands commands = fcc->getControlCommands();
            
            // Apply flight envelope protection
            commands = fep->protectCommands(commands);
            
            // Apply stall protection
            commands = sps->protectCommands(commands);
            
            // Display current status with proper logging
            AP_LOG_INFO(Subsystem::GENERAL, "Airspeed: " + 
                       std::to_string(fused_state.airspeed) + " knots");
            AP_LOG_INFO(Subsystem::GENERAL, "Altitude: " + 
                       std::to_string(fused_state.altitude) + " feet");
            AP_LOG_INFO(Subsystem::GENERAL, "AoA: " + 
                       std::to_string(fused_state.angle_of_attack) + " degrees");
            
            // Display stall protection state
            std::string sps_state;
            switch (sps->getState()) {
                case StallProtectionState::NORMAL:
                    sps_state = "NORMAL";
                    break;
                case StallProtectionState::APPROACHING_STALL:
                    sps_state = "APPROACHING STALL";
                    break;
                case StallProtectionState::STALL_WARNING:
                    sps_state = "STALL WARNING";
                    break;
                case StallProtectionState::STALL_PROTECTION:
                    sps_state = "STALL PROTECTION";
                    break;
                case StallProtectionState::STALLED:
                    sps_state = "STALLED";
                    break;
            }
            AP_LOG_INFO(Subsystem::GENERAL, "Stall Protection State: " + sps_state);
            
            // Log the control commands
            AP_LOG_INFO(Subsystem::GENERAL, "Control Commands:");
            AP_LOG_INFO(Subsystem::GENERAL, "  Elevator: " + 
                       std::to_string(commands.elevator));
            AP_LOG_INFO(Subsystem::GENERAL, "  Aileron: " + 
                       std::to_string(commands.aileron));
            AP_LOG_INFO(Subsystem::GENERAL, "  Rudder: " + 
                       std::to_string(commands.rudder));
            AP_LOG_INFO(Subsystem::GENERAL, "  Throttle: " + 
                       std::to_string(commands.throttle));
            
            // In a real system, commands would be sent to actuators
            
            // Short delay to simulate update rate
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        
        // Stop the FCC
        fcc->stop();
        
        AP_LOG_INFO(Subsystem::GENERAL, "Pepe Autopilot shutting down...");
        
        // Flush log buffers before exit
        Logger::getInstance().flush();
        
    } catch (const std::exception& e) {
        AP_LOG_CRITICAL(Subsystem::GENERAL, 
                      "Unhandled exception in main: " + std::string(e.what()));
        return 1;
    }
    
    return 0;
}
