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
#include "rtos_integration.h"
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
    std::cout << "  --rtos=NAME        Select RTOS (SafeRTOS, FreeRTOS, VxWorks, QNX)" << std::endl;
    std::cout << "  --help             Display this help message" << std::endl;
}

// Function to parse command line parameters
bool parseCommandLine(int argc, char** argv, AircraftType& aircraft_type, 
                     LogLevel& log_level, std::string& log_file, std::string& rtos_name) {
    // Default values
    aircraft_type = AircraftType::GENERIC_NARROW_BODY;
    log_level = LogLevel::INFO;
    log_file = "";
    rtos_name = "SafeRTOS";
    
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
        } else if (strncmp(argv[i], "--rtos=", 7) == 0) {
            rtos_name = argv[i] + 7;
            
            // Validate RTOS name
            if (rtos_name != "SafeRTOS" && rtos_name != "FreeRTOS" && 
                rtos_name != "VxWorks" && rtos_name != "QNX") {
                std::cerr << "Unknown RTOS: " << rtos_name << std::endl;
                std::cerr << "Available RTOS options: SafeRTOS, FreeRTOS, VxWorks, QNX" << std::endl;
                return false;
            }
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
 * @brief Main entry point for Pepe Autopilot with RTOS integration
 * 
 * This version of the main function initializes the RTOS and runs the autopilot
 * system using the RTOS scheduler.
 */
int main(int argc, char** argv) {
    // Parse command line arguments
    AircraftType selected_type;
    LogLevel log_level;
    std::string log_file;
    std::string rtos_name;
    
    if (!parseCommandLine(argc, argv, selected_type, log_level, log_file, rtos_name)) {
        return 1;
    }
    
    // Initialize error manager
    ErrorManager::getInstance().initialize();
    
    // Initialize logger
    Logger::getInstance().initialize(log_level, LogLevel::DEBUG, log_file);
    
    AP_LOG_INFO(Subsystem::GENERAL, "Starting Pepe Autopilot with RTOS...");
    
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
    
    // Initialize RTOS
    AP_LOG_INFO(Subsystem::GENERAL, "Initializing RTOS: " + rtos_name);
    
    // Get the default RTOS configuration
    AutopilotRTOSConfig rtos_config = RTOSIntegrationManager::getDefaultConfig();
    
    // Customize the RTOS configuration based on aircraft type
    if (selected_type == AircraftType::GENERIC_WIDE_BODY) {
        // Wide body aircraft might have more sensors and processing
        rtos_config.total_heap_size = 2097152;  // 2 MB
    } else if (selected_type == AircraftType::GENERIC_REGIONAL) {
        // Regional aircraft might have fewer sensors
        rtos_config.total_heap_size = 1048576;  // 1 MB
    }
    
    // Initialize the RTOS
    if (!initializeRTOS(rtos_config)) {
        AP_LOG_CRITICAL(Subsystem::GENERAL, "Failed to initialize RTOS");
        return 1;
    }
    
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
        
        // Start the RTOS - this will start the scheduler and run the tasks
        AP_LOG_INFO(Subsystem::GENERAL, "Starting RTOS...");
        
        if (!startRTOS()) {
            AP_LOG_CRITICAL(Subsystem::GENERAL, "Failed to start RTOS");
            return 1;
        }
        
        AP_LOG_INFO(Subsystem::GENERAL, 
                  "RTOS started successfully. Pepe Autopilot is now running...");
        
        // In a real application, the RTOS scheduler would take over at this point,
        // and the main function would not return until the system is shut down.
        // For this example, we'll just wait for a few seconds and then exit.
        
        // Wait for 10 seconds
        std::this_thread::sleep_for(std::chrono::seconds(10));
        
        // Stop the RTOS
        AP_LOG_INFO(Subsystem::GENERAL, "Stopping RTOS...");
        
        if (!stopRTOS()) {
            AP_LOG_CRITICAL(Subsystem::GENERAL, "Failed to stop RTOS");
            return 1;
        }
        
        AP_LOG_INFO(Subsystem::GENERAL, "RTOS stopped successfully");
        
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
