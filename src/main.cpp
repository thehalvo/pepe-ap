#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "application_sensor_registration.h"
#include "arinc429_sensor_input_adapter.h"
#include "arinc_429_interface.h"
#include "sensor_interface.h"
#include "data_fusion.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "advanced_fault_handling/arinc653_health_monitor.h"
#include "aircraft_configuration.h"
#include "warning_system.h"
#include "visualization.h"
#include "error_management.h"
#include "logger.h"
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
    
    // Initialize logger
    Logger::getInstance().initialize(LogLevel::DEBUG, LogLevel::DEBUG);
    
    // Initialize error manager
    ErrorManager::getInstance().initialize();
    
    // Register error callback for critical errors
    ErrorManager::getInstance().registerErrorCallback(
        [](const ErrorInfo& error) {
            if (error.severity >= ErrorSeverity::CRITICAL) {
                std::cerr << "CRITICAL ERROR: " << error.message << std::endl;
            }
        },
        ErrorSeverity::CRITICAL
    );
    
    // Load aircraft configuration
    std::cout << "Loading aircraft configuration..." << std::endl;
    AP_LOG_INFO(Subsystem::GENERAL, "Loading aircraft configuration");
    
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
    AP_LOG_INFO(Subsystem::GENERAL, "Aircraft: " + aircraft_config.name + " (ID: " + aircraft_config.aircraft_id + ")");
    
    // Create components
    std::cout << "Creating system components..." << std::endl;
    AP_LOG_INFO(Subsystem::GENERAL, "Creating system components");
    
    // Create visualization manager
    auto& viz_manager = VisualizationManager::getInstance();
    
    // Create warning system
    auto warning_system = createWarningSystem();
    
    // Set visualization manager for the warning system
    dynamic_cast<StandardWarningSystem*>(warning_system.get())->setVisualizationManager(&viz_manager);
    
    // Create sensor interface
    auto sensor_interface = std::make_shared<SensorInterface>();

    if (registerApplicationSensors(*sensor_interface) != StatusCode::OK) {
        std::cerr << "Failed to register application sensors" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to register application sensors");
        return 1;
    }
    
    // Create data fusion manager
    auto data_fusion = std::make_unique<DataFusionManager>();
    
    // Create flight envelope protection
    auto fep = createFEP(aircraft_config);
    
    // Create stall protection system with warning system
    auto sps = createSPS(aircraft_config, warning_system.get());
    
    // Create autopilot flight director
    auto afdm = std::make_unique<AutopilotFlightDirector>(aircraft_config);

    autopilot::arinc653::ActiveHealthMonitor arinc653_health_monitor(nullptr);

    // Create flight control computer (50Hz nominal update rate)
    auto fcc = std::make_shared<FlightControlComputer>(50.0);

    auto arinc_sensor_adapter =
        avionics::ARINC429SensorInputAdapterFactory::createDualRedundant();
    avionics::ARINC429Interface::Config arinc_sensor_config;
    arinc_sensor_config.data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
    arinc_sensor_config.port_name = "application_sensor_bus";
    auto arinc_sensor_interface = std::shared_ptr<avionics::ARINC429Interface>(
        avionics::createARINC429Interface(arinc_sensor_config));

    // Set aircraft configuration on FCC
    fcc->setAircraftConfiguration(aircraft_config);
    
    // Initialize components
    std::cout << "Initializing components..." << std::endl;
    AP_LOG_INFO(Subsystem::GENERAL, "Initializing components");
    
    // Initialize visualization manager
    if (viz_manager.initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize visualization manager" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize visualization manager");
        return 1;
    }
    
    // Initialize warning system
    if (warning_system->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize warning system" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize warning system");
        return 1;
    }
    
    // Register for warnings
    warning_system->registerWarningCallback(
        [](const ActiveWarning& warning) {
            std::cout << "WARNING: [" << warningPriorityToString(warning.config.priority) << "] " 
                     << warning.config.message << std::endl;
        }
    );
    
    if (sensor_interface->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize sensor interface" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize sensor interface");
        return 1;
    }

    if (!sensor_interface->checkDALARedundancyCompliance()) {
        std::cerr << "Application sensor redundancy check failed" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Application sensor redundancy check failed");
        return 1;
    }

    AP_LOG_INFO(Subsystem::GENERAL,
                "Registered air data sensors: " +
                    std::to_string(sensor_interface->getValidAirDataSensorCount()));
    AP_LOG_INFO(Subsystem::GENERAL,
                "Registered inertial sensors: " +
                    std::to_string(sensor_interface->getValidInertialSensorCount()));
    
    if (data_fusion->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize data fusion" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize data fusion");
        return 1;
    }
    
    if (fep->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize flight envelope protection" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize flight envelope protection");
        return 1;
    }
    
    if (sps->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize stall protection system" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize stall protection system");
        return 1;
    }
    
    if (afdm->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize autopilot flight director" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize autopilot flight director");
        return 1;
    }
    
    if (fcc->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize flight control computer" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize flight control computer");
        return 1;
    }

    if (!arinc_sensor_adapter || !arinc_sensor_interface ||
        arinc_sensor_interface->initialize() != StatusCode::OK ||
        arinc_sensor_adapter->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize ARINC sensor input path" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize ARINC sensor input path");
        return 1;
    }

    if (arinc_sensor_adapter->connectARINC429Interface(
            "application_sensor_bus", arinc_sensor_interface) != StatusCode::OK ||
        arinc_sensor_adapter->connectSensorInterface(sensor_interface) != StatusCode::OK ||
        arinc_sensor_adapter->connectFCC(fcc) != StatusCode::OK) {
        std::cerr << "Failed to connect ARINC sensor input path" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to connect ARINC sensor input path");
        return 1;
    }

    AP_LOG_INFO(Subsystem::GENERAL, "ARINC sensor adapter connected to sensor interface");

    // =====================================================================
    // FR-FCC-05: Flight Phase Synchronization between AFD and FCC
    // Register AFD flight phase callback to synchronize FCC state
    // =====================================================================
    afdm->setFlightPhaseChangeCallback(
        [&fcc](const FlightPhaseChangeEvent& event) {
            fcc->onFlightPhaseChange(event);
        });

    // Set initial flight phase synchronization
    fcc->setFlightPhase(afdm->getCurrentFlightPhase());
    std::cout << "Flight phase synchronization established between AFD and FCC" << std::endl;

    autopilot::arinc653::HealthMonitoringConfig arinc653_health_config;
    arinc653_health_config.enable_automatic_recovery = false;
    if (!arinc653_health_monitor.initialize(arinc653_health_config)) {
        std::cerr << "Failed to initialize ARINC 653 health monitor" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize ARINC 653 health monitor");
        return 1;
    }

    const std::map<uint32_t, int> arinc653_partition_to_channel = {
        {0, 0},
        {1, 1},
        {2, 2}
    };
    if (fcc->connectARINC653HealthMonitor(
            arinc653_health_monitor, arinc653_partition_to_channel) != StatusCode::OK) {
        std::cerr << "Failed to connect ARINC 653 health monitor to FCC" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to connect ARINC 653 health monitor to FCC");
        return 1;
    }

    if (!arinc653_health_monitor.start()) {
        std::cerr << "Failed to start ARINC 653 health monitor" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to start ARINC 653 health monitor");
        fcc->disconnectARINC653HealthMonitor();
        return 1;
    }

    // Run self-tests
    std::cout << "Running self-tests..." << std::endl;
    AP_LOG_INFO(Subsystem::GENERAL, "Running self-tests");
    
    if (warning_system->selfTest() != StatusCode::OK) {
        std::cerr << "Warning system self-test failed" << std::endl;
        AP_LOG_WARNING(Subsystem::GENERAL, "Warning system self-test failed");
        // Continue anyway, not critical
    }
    
    // Start the FCC
    if (fcc->start() != StatusCode::OK) {
        std::cerr << "Failed to start flight control computer" << std::endl;
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    if (arinc_sensor_adapter->startReception() != StatusCode::OK) {
        std::cerr << "Failed to start ARINC sensor input path" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to start ARINC sensor input path");
        fcc->stop();
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }
    
    std::cout << "All components initialized and started successfully." << std::endl;
    std::cout << "Autopilot System is now running..." << std::endl;
    
    // In a real implementation, this would be an event loop processing
    // sensor data, control commands, etc. For this example, we'll just
    // simulate a few updates and then exit.
    
    // Simulate main loop
    for (int i = 0; i < 20; ++i) {
        std::cout << "\nUpdate cycle " << (i + 1) << ":" << std::endl;
        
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
        if (sensor_interface->update() != StatusCode::OK) {
            std::cerr << "Sensor interface update failed" << std::endl;
            AP_LOG_ERROR(Subsystem::GENERAL, "Sensor interface update failed");
            break;
        }

        const SensorData simulation_source_data = sensor_interface->getSensorData();

        const StatusCode airspeed_status = arinc_sensor_interface->transmitAirspeed(
            simulation_source_data.state.airspeed);
        const StatusCode altitude_status = arinc_sensor_interface->transmitAltitude(
            simulation_source_data.state.altitude);
        const StatusCode attitude_status = arinc_sensor_interface->transmitAttitude(
            simulation_source_data.state.attitude.pitch,
            simulation_source_data.state.attitude.roll,
            simulation_source_data.state.attitude.yaw);
        const StatusCode aoa_status = arinc_sensor_interface->transmitAngleOfAttack(
            simulation_source_data.state.angle_of_attack);
        const StatusCode vertical_speed_status = arinc_sensor_interface->transmitVerticalSpeed(
            simulation_source_data.state.vertical_speed);

        if (airspeed_status != StatusCode::OK || altitude_status != StatusCode::OK ||
            attitude_status != StatusCode::OK || aoa_status != StatusCode::OK ||
            vertical_speed_status != StatusCode::OK) {
            std::cerr << "ARINC sensor source transmission failed" << std::endl;
            AP_LOG_ERROR(Subsystem::GENERAL, "ARINC sensor source transmission failed");
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        SensorData sensor_data = sensor_interface->getSensorData();
        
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

        // Update flight director with pilot inputs
        afdm->processInputs(fused_state, pilot_input);

        // Process pilot override detection via AFD (FR-AFDM-06)
        afdm->processAdvancedPilotOverride(pilot_input, fused_state);

        // =====================================================================
        // FR-FCC-06: Pilot Control Input Integration
        // Coordinate AFD and FCC for proper pilot input handling
        // =====================================================================

        // Pass pilot inputs to FCC for integration
        fcc->setPilotInputs(pilot_input);

        // Get autopilot commands from AFD and pass to FCC
        ControlCommands autopilot_commands = afdm->generateControlCommands(fused_state, pilot_input);
        fcc->setAutopilotCommands(autopilot_commands, afdm->getActiveMode());

        // Pass override state from AFD to FCC for proper command blending
        fcc->setPilotOverrideState(
            afdm->isPilotOverrideActive(),
            afdm->isGracefulTransitionInProgress(),
            afdm->isPilotOverrideActive() ? 1.0 : (afdm->isGracefulTransitionInProgress() ? 0.5 : 0.0)
        );

        // Integrate control inputs per FR-FCC-06
        ControlCommands commands = fcc->integrateControlInputs(fused_state);
        
        // Apply flight envelope protection
        commands = fep->protectCommands(commands);
        
        // Apply stall protection
        commands = sps->protectCommands(commands);
        
        // Update warning system
        warning_system->update(0.1);  // 100ms update rate
        
        // Update visualization with current state
        viz_manager.update(fused_state, commands, fcc.get(), fep.get(), sensor_interface.get());
        
        // Display current status
        std::cout << "Airspeed: " << fused_state.airspeed << " knots" << std::endl;
        std::cout << "Altitude: " << fused_state.altitude << " feet" << std::endl;
        std::cout << "AoA: " << fused_state.angle_of_attack << " degrees" << std::endl;
        std::cout << "AoA Margin: " << sps->getAoAMargin() << " degrees" << std::endl;
        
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
        
        // Display stick shaker/pusher status
        StickShakerStatus shaker_status = sps->getStickShakerStatus();
        StickPusherStatus pusher_status = sps->getStickPusherStatus();
        
        std::cout << "Stick Shaker: " << (shaker_status.active ? "ACTIVE" : "Inactive")
                 << " (Intensity: " << shaker_status.intensity << ")" << std::endl;
        std::cout << "Stick Pusher: " << (pusher_status.active ? "ACTIVE" : "Inactive")
                 << " (Force: " << pusher_status.force << ")" << std::endl;
        
        // Display active warnings
        std::vector<ActiveWarning> active_warnings = warning_system->getActiveWarnings();
        if (!active_warnings.empty()) {
            std::cout << "Active Warnings:" << std::endl;
            for (const auto& warning : active_warnings) {
                std::cout << "  - [" << warningPriorityToString(warning.config.priority) << "] "
                         << warning.config.message << std::endl;
            }
        }
        
        std::cout << "Control Commands:" << std::endl;
        std::cout << "  Elevator: " << commands.elevator << std::endl;
        std::cout << "  Aileron: " << commands.aileron << std::endl;
        std::cout << "  Rudder: " << commands.rudder << std::endl;
        std::cout << "  Throttle: " << commands.throttle << std::endl;
        
        // In a real system, commands would be sent to actuators
        
        // Generate visualization output
        if (i % 5 == 0) {  // Every 5 cycles
            viz_manager.generateOutputs("./viz_output");
        }
        
        // Short delay to simulate update rate
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }
    
    arinc_sensor_adapter->stopReception();

    // Stop the FCC
    fcc->stop();
    fcc->disconnectARINC653HealthMonitor();
    arinc653_health_monitor.stop();
    
    // Deactivate all warnings
    std::vector<ActiveWarning> active_warnings = warning_system->getActiveWarnings();
    for (const auto& warning : active_warnings) {
        warning_system->deactivateWarning(warning.config.id);
    }
    
    // Generate final visualization output
    viz_manager.generateOutputs("./viz_output_final");
    
    std::cout << "\nAutopilot System shutting down..." << std::endl;
    AP_LOG_INFO(Subsystem::GENERAL, "Autopilot System shutting down");
    
    return 0;
}
