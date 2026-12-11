#include "flight_control_computer.h"
#include "fcc_hardware_configuration_provider.h"
#include "multi_fcc_hardware_architecture.h"
#include "afdm_fcc_command_interface.h"
#include "fcc_fms_navigation_interface.h"
#include "autopilot_flight_director.h"
#include "application_sensor_registration.h"
#include "arinc429_ins_gps_labels.h"
#include "arinc429_sensor_input_adapter.h"
#include "arinc_429_interface.h"
#include "sensor_interface.h"
#include "sensor_health_maintenance_interface.h"
#include "maintenance_computer_interface.h"
#include "data_fusion.h"
#include "cross_system_coordination_framework.h"
#include "fcc_fep_coordinator.h"
#include "afd_sps_coordinator.h"
#include "fep_stall_protection_coordinator.h"
#include "sensor_data_coordinator.h"
#include "system_integration_coordinator.h"
#include "flight_envelope_protection.h"
#include "flight_data_recorder_interface.h"
#include "stall_protection.h"
#include "sps_failure_annunciation.h"
#include "sps_autopilot_interface.h"
#include "advanced_fault_handling/arinc653_health_monitor.h"
#include "aircraft_configuration.h"
#include "application_runtime_configuration.h"
#include "fms_interface.h"
#include "navigation_database.h"
#include "cockpit_display_status_interface.h"
#include "pilot_interfaces/cockpit_display_coordinator.h"
#include "arinc664_display_driver.h"
#include "pilot_control_input_adapter.h"
#include "hal/afdx_hal_interface.h"
#include "hal/platform/platform_hal.h"
#include "warning_system.h"
#include "visualization.h"
#include "error_management.h"
#include "logger.h"
#include "watchdog_monitor.h"
#include "rtos_integration.h"
#include "autopilot_rtos_scheduler.h"
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstdint>
#include <iostream>
#include <memory>
#include <thread>
#include <utility>
#include <vector>
#if defined(__APPLE__)
#include <pthread.h>
#endif

using namespace ap;

namespace {

volatile std::sig_atomic_t shutdown_requested = 0;

void requestShutdown(int) {
    shutdown_requested = 1;
}

bool waitForSensorInputReady(
    const avionics::ARINC429SensorInputAdapter& adapter,
    const std::array<std::shared_ptr<avionics::ARINC429Interface>, 2>& buses) {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::seconds(2);
    do {
        bool buses_healthy = true;
        for (const auto& bus : buses) {
            buses_healthy = buses_healthy && bus && bus->isInitialized() &&
                            bus->isHealthy();
        }

        const auto compliance = adapter.getComplianceStatus();
        const auto mapping = adapter.getCurrentSensorData();
        const bool critical_data_valid =
            mapping.sensor_data.airspeed_valid &&
            mapping.sensor_data.altitude_valid &&
            mapping.sensor_data.attitude_valid &&
            mapping.sensor_data.aoa_valid &&
            mapping.sensor_data.rates_valid &&
            mapping.airspeed_from_arinc && mapping.altitude_from_arinc &&
            mapping.attitude_from_arinc && mapping.aoa_from_arinc &&
            mapping.rates_from_arinc && mapping.heading_from_arinc;

        if (buses_healthy && compliance.ir_fcc_01_compliant &&
            compliance.redundant_sources_available && critical_data_valid) {
            return true;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    } while (std::chrono::steady_clock::now() < deadline);

    return false;
}

}

/**
 * @brief Main entry point for the Autopilot System
 * 
 * This is a simple demonstration program that creates all the main components
 * and shows how they would interact in a real system.
 */
int main(int argc, char** argv) {
    if (std::signal(SIGINT, requestShutdown) == SIG_ERR ||
        std::signal(SIGTERM, requestShutdown) == SIG_ERR) {
        std::cerr << "Failed to register application shutdown signals" << std::endl;
        return 1;
    }

    std::cout << "Autopilot System - Starting up..." << std::endl;
    
    // Initialize logger
    Logger::getInstance().initialize(LogLevel::INFO, LogLevel::DEBUG);
    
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
    if (!config_manager.loadConfiguration(selected_type)) {
        std::cerr << "Failed to load aircraft configuration: "
                  << config_manager.getLastError() << std::endl;
        return 1;
    }
    const ApplicationRuntimeConfiguration runtime_config =
        ApplicationRuntimeConfiguration::fromEnvironment(
            config_manager.getConfiguration());
    std::string configuration_error;
    if (!runtime_config.validate(configuration_error)) {
        std::cerr << "Invalid runtime configuration: " << configuration_error
                  << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Invalid runtime configuration: " + configuration_error);
        return 1;
    }
    const bool simulation_mode =
        runtime_config.hardware_mode == RuntimeHardwareMode::SIMULATION;
    std::cout << "Hardware mode: "
              << (simulation_mode ? "simulation" : "production") << std::endl;
    const auto& aircraft_config = runtime_config.aircraft;
    
    std::cout << "Aircraft: " << aircraft_config.name << " (ID: " << aircraft_config.aircraft_id << ")" << std::endl;
    AP_LOG_INFO(Subsystem::GENERAL, "Aircraft: " + aircraft_config.name + " (ID: " + aircraft_config.aircraft_id + ")");
    
    // Create components
    std::cout << "Creating system components..." << std::endl;
    AP_LOG_INFO(Subsystem::GENERAL, "Creating system components");
    
    // Create visualization manager
    auto& viz_manager = VisualizationManager::getInstance();
    
    // Create warning system
    std::shared_ptr<WarningSystem> warning_system = createWarningSystem();
    
    // Set visualization manager for the warning system
    auto* standard_warning_system =
        dynamic_cast<StandardWarningSystem*>(warning_system.get());
    if (!standard_warning_system) {
        std::cerr << "Failed to create standard warning system" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to create standard warning system");
        return 1;
    }
    standard_warning_system->setVisualizationManager(&viz_manager);
    
    // Create sensor interface
    auto sensor_interface = std::make_shared<SensorInterface>();

    if (simulation_mode &&
        registerApplicationSensors(*sensor_interface) != StatusCode::OK) {
        std::cerr << "Failed to register application sensors" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to register application sensors");
        return 1;
    }
    
    // Create data fusion manager
    auto data_fusion = std::make_shared<DataFusionManager>();
    
    // Create flight envelope protection
    auto fep = std::make_shared<StandardFEP>(
        aircraft_config, warning_system.get());

    auto flight_data_recorder =
        std::make_shared<StandardFlightDataRecorderInterface>();
    const StatusCode fdr_status =
        flight_data_recorder->initialize(FDRInterfaceConfig{});
    if (fdr_status != StatusCode::SUCCESS || !flight_data_recorder->isHealthy()) {
        std::cerr << "Failed to initialize the Flight Data Recorder" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to initialize the Flight Data Recorder");
        return 1;
    }

    if (fep->setFlightDataRecorder(flight_data_recorder) != StatusCode::SUCCESS) {
        std::cerr << "Failed to connect FEP event logging to the Flight Data Recorder"
                  << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to connect FEP event logging to the Flight Data Recorder");
        return 1;
    }

    // Create stall protection system with warning system
    std::shared_ptr<StallProtectionSystem> sps =
        createSPS(aircraft_config, warning_system.get());
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    if (!standard_sps) {
        std::cerr << "Failed to create standard stall protection system" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to create standard stall protection system");
        return 1;
    }
    auto sps_failure_annunciation =
        std::make_shared<SPSFailureAnnunciationController>(warning_system.get());
    if (standard_sps->setFailureAnnunciationController(
            sps_failure_annunciation) != StatusCode::OK) {
        std::cerr << "Failed to initialize SPS failure annunciation" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to initialize SPS failure annunciation");
        return 1;
    }
    const StatusCode sps_recorder_status =
        standard_sps->initializeFDRIntegration(flight_data_recorder.get());
    if (sps_recorder_status != StatusCode::SUCCESS ||
        !standard_sps->isFDRRecordingActive()) {
        std::cerr << "Failed to connect SPS event logging to the Flight Data Recorder"
                  << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to connect SPS event logging to the Flight Data Recorder");
        return 1;
    }
    standard_sps->setHardwareRequiredAtStartup(!simulation_mode);
    
    // Create autopilot flight director
    auto afdm = std::make_shared<AutopilotFlightDirector>(aircraft_config);
    auto fms = std::make_shared<FMSInterface>(aircraft_config);
    auto navigation_database =
        std::make_shared<NavigationDatabaseManager>(aircraft_config);
    auto fcc_fms_navigation = std::make_shared<FCCFMSNavigationInterface>();

    if (afdm->setWarningSystem(warning_system) != StatusCode::OK ||
        afdm->initializeFMSIntegration(fms, navigation_database) != StatusCode::OK) {
        std::cerr << "Failed to connect flight director support systems" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to connect flight director support systems");
        return 1;
    }

    autopilot::arinc653::ActiveHealthMonitor arinc653_health_monitor(nullptr);

    // Create flight control computer (50Hz nominal update rate)
    auto fcc = std::make_shared<FlightControlComputer>(
        aircraft_config, runtime_config.fcc_update_rate_hz);
    std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal =
        simulation_mode
            ? std::make_shared<autopilot::hal::platform::SimulationHAL>()
            : autopilot::hal::platform::PlatformHALProviderRegistry::get();
    if (!platform_hal) {
        std::cerr << "No platform HAL is registered for FCC memory protection"
                  << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "No platform HAL is registered for FCC memory protection");
        return 1;
    }

    auto fcc_memory_protection =
        std::make_shared<FCCMemoryProtectionController>();
    fcc->setPlatformHAL(platform_hal);
    fcc->setMemoryProtectionController(fcc_memory_protection);
    const auto memory_protection_status = fcc->getMemoryProtectionStatus();
    if (!fcc_memory_protection->isInitialized() ||
        !memory_protection_status.all_regions_configured ||
        memory_protection_status.active_region_count != 9) {
        std::cerr << "FCC memory protection initialization failed" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "FCC memory protection initialization failed");
        return 1;
    }

    auto fcc_hardware_provider = simulation_mode
        ? createSimulationFCCHardwareConfigurationProvider()
        : FCCHardwareConfigurationProviderRegistry::get();
    if (!fcc_hardware_provider) {
        std::cerr << "No physical FCC hardware provider is registered" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "No physical FCC hardware provider is registered");
        return 1;
    }

    const std::vector<std::string> fcc_sensor_sources = {
        runtime_config.primary_sensor_bus,
        runtime_config.secondary_sensor_bus};
    std::vector<FCCHardwareConfig> fcc_channel_configs;
    const StatusCode provider_status = fcc_hardware_provider->createChannels(
        aircraft_config,
        runtime_config.fcc_update_rate_hz,
        fcc_sensor_sources,
        fcc_channel_configs);
    if (provider_status != StatusCode::SUCCESS ||
        fcc_channel_configs.size() != fcc_sensor_sources.size()) {
        std::cerr << "FCC hardware provider could not create two independent channels"
                  << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "FCC hardware provider could not create two independent channels");
        return 1;
    }
    for (auto& channel_config : fcc_channel_configs) {
        channel_config.externally_scheduled_control = true;
    }

    auto multi_fcc_architecture = std::make_shared<MultiFCCHardwareArchitecture>(
        2,
        simulation_mode ? FCCHardwareExecutionMode::SIMULATION
                        : FCCHardwareExecutionMode::PHYSICAL);
    const StatusCode channel_status =
        multi_fcc_architecture->initialize(fcc_channel_configs);
    if (channel_status != StatusCode::SUCCESS ||
        (!simulation_mode &&
         !multi_fcc_architecture->isPhysicalRedundancyEstablished())) {
        std::cerr << "Independent FCC channel initialization failed" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Independent FCC channel initialization failed");
        return 1;
    }

    if (fcc->setMultiFCCHardwareArchitecture(multi_fcc_architecture) !=
        StatusCode::SUCCESS) {
        std::cerr << "Failed to connect the FCC channel architecture" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to connect the FCC channel architecture");
        return 1;
    }
    if (!simulation_mode) {
        std::vector<FCCPhysicalChannelConfiguration> physical_channels;
        physical_channels.reserve(fcc_channel_configs.size());
        for (const auto& channel : fcc_channel_configs) {
            physical_channels.push_back(channel.physical_resources);
        }
        if (fcc->setPhysicalChannelConfigurations(physical_channels) !=
            StatusCode::SUCCESS) {
            std::cerr << "Invalid FCC physical channel configuration" << std::endl;
            AP_LOG_CRITICAL(Subsystem::GENERAL,
                            "Invalid FCC physical channel configuration");
            return 1;
        }
    }
    fcc->setHardwareRequiredAtStartup(false);

    auto afdm_fcc_command_interface =
        std::make_shared<AFDMFCCCommandInterface>();
    if (afdm_fcc_command_interface->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize AFDM FCC command interface" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to initialize AFDM FCC command interface");
        return 1;
    }
    if (afdm->setFCCCommandInterface(afdm_fcc_command_interface) !=
        StatusCode::OK) {
        std::cerr << "Failed to assign AFDM mode authority" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to assign AFDM mode authority");
        return 1;
    }
    fcc->setAFDMCommandInterface(afdm_fcc_command_interface);
    fcc->setSPS(sps);

    auto sps_autopilot_interface =
        std::make_shared<AFDMFCCSPSAutopilotInterface>(sps, afdm, fcc);
    if (!sps_autopilot_interface->isConfigured() ||
        sps->setAutopilotInterface(sps_autopilot_interface.get()) != StatusCode::OK) {
        std::cerr << "Failed to connect stall protection to the AFDM and FCC command path"
                  << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to connect stall protection to the AFDM and FCC command path");
        return 1;
    }

    auto coordination_framework =
        std::make_shared<CrossSystemCoordinationFramework>();
    auto fcc_fep_coordinator = createFCCFEPCoordinator(
        fcc, fep, coordination_framework);
    auto afd_sps_coordinator = createAFDSPSCoordinator(
        afdm, sps, coordination_framework);
    auto fep_sps_coordinator = std::make_shared<FEPStallProtectionCoordinator>(
        fep, sps);
    auto sensor_data_coordinator = createSensorCoordinator(
        coordination_framework, data_fusion);

    if (!fcc_fep_coordinator || !afd_sps_coordinator ||
        !fep_sps_coordinator || !sensor_data_coordinator ||
        fcc_fep_coordinator->initialize() != StatusCode::OK ||
        afd_sps_coordinator->initialize() != StatusCode::OK ||
        sensor_data_coordinator->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize cross system coordination" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to initialize cross system coordination");
        return 1;
    }

    fcc->setFCCFEPCoordinationModule(std::shared_ptr<FCCFEPCoordinationModule>(
        std::move(fcc_fep_coordinator)));
    fcc->setAFDSPSCoordinationModule(std::shared_ptr<AFDSPSCoordinationModule>(
        std::move(afd_sps_coordinator)));

    auto arinc_sensor_adapter =
        avionics::ARINC429SensorInputAdapterFactory::createDualRedundant(
            fcc_sensor_sources);
    avionics::ARINC429Interface::Config primary_sensor_bus_config;
    primary_sensor_bus_config.data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
    primary_sensor_bus_config.port_name = runtime_config.primary_sensor_bus;
    auto primary_sensor_bus = std::shared_ptr<avionics::ARINC429Interface>(
        avionics::createARINC429Interface(primary_sensor_bus_config));

    avionics::ARINC429Interface::Config secondary_sensor_bus_config;
    secondary_sensor_bus_config.data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
    secondary_sensor_bus_config.port_name = runtime_config.secondary_sensor_bus;
    auto secondary_sensor_bus = std::shared_ptr<avionics::ARINC429Interface>(
        avionics::createARINC429Interface(secondary_sensor_bus_config));

    if (registerApplicationBusSensors(
            *sensor_interface,
            runtime_config.primary_sensor_bus,
            runtime_config.secondary_sensor_bus,
            runtime_config.primary_aoa_sensor_id,
            runtime_config.secondary_aoa_sensor_id) != StatusCode::OK) {
        std::cerr << "Failed to register bus sensor sources" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to register bus sensor sources");
        return 1;
    }

    auto cockpit_display_status_interface =
        std::make_shared<CockpitDisplayStatusInterface>();
    DisplayStatusConfig cockpit_display_status_config;
    cockpit_display_status_config.update_interval = runtime_config.display_status_interval;
    cockpit_display_status_config.data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
    cockpit_display_status_config.enable_redundant_transmission =
        runtime_config.redundant_display_status;

    avionics::ARINC429Interface::Config cockpit_display_bus_config;
    cockpit_display_bus_config.data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
    cockpit_display_bus_config.port_name = runtime_config.display_status_bus;
    auto cockpit_display_bus = std::shared_ptr<avionics::ARINC429Interface>(
        avionics::createARINC429Interface(cockpit_display_bus_config));

    const auto transmitSensorDataOnBus = [](const std::shared_ptr<avionics::ARINC429Interface>& bus) {
        const StatusCode airspeed_status = bus->transmitAirspeed(250.0);
        const StatusCode altitude_status = bus->transmitAltitude(10000.0);
        const StatusCode attitude_status = bus->transmitAttitude(2.0, 0.0, 180.0);
        const StatusCode aoa_status = bus->transmitAngleOfAttack(3.0);
        const StatusCode vertical_speed_status = bus->transmitVerticalSpeed(0.0);
        const StatusCode pitch_rate_status = bus->transmitLabel(
            avionics::ARINC429Label::PITCH_RATE,
            avionics::ARINC429Interface::encodeFloatToARINC429(0.0F));
        const StatusCode roll_rate_status = bus->transmitLabel(
            avionics::ARINC429Label::ROLL_RATE,
            avionics::ARINC429Interface::encodeFloatToARINC429(0.0F));
        const StatusCode yaw_rate_status = bus->transmitLabel(
            avionics::ARINC429Label::YAW_RATE,
            avionics::ARINC429Interface::encodeFloatToARINC429(0.0F));
        const StatusCode latitude_status = bus->transmitLabel(
            avionics::ARINC429Label::PRESENT_POSITION_LATITUDE,
            avionics::ARINC429Interface::encodeFloatToARINC429(40.0F, 1000.0F));
        const StatusCode longitude_status = bus->transmitLabel(
            avionics::ARINC429Label::PRESENT_POSITION_LONGITUDE,
            avionics::ARINC429Interface::encodeFloatToARINC429(-74.0F, 1000.0F));
        ARINC429GPSWord gps_hpl_word;
        gps_hpl_word.setLabel(arinc429_gps_labels::GPS_HPL);
        gps_hpl_word.setProtectionLevels(5.0, 0.0);
        gps_hpl_word.setSSM(static_cast<uint8_t>(
            avionics::ARINC429SSM::NORMAL_OPERATION));
        gps_hpl_word.calculateParity();
        const StatusCode gps_hpl_status = bus->transmitWord(gps_hpl_word);

        if (airspeed_status != StatusCode::OK || altitude_status != StatusCode::OK ||
            attitude_status != StatusCode::OK || aoa_status != StatusCode::OK ||
            vertical_speed_status != StatusCode::OK || pitch_rate_status != StatusCode::OK ||
            roll_rate_status != StatusCode::OK || yaw_rate_status != StatusCode::OK ||
            latitude_status != StatusCode::OK || longitude_status != StatusCode::OK ||
            gps_hpl_status != StatusCode::OK) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        return StatusCode::OK;
    };

    const auto transmitSimulationSensorData =
        [&primary_sensor_bus, &secondary_sensor_bus, &transmitSensorDataOnBus]() {
            for (const auto& bus : {primary_sensor_bus, secondary_sensor_bus}) {
                if (transmitSensorDataOnBus(bus) != StatusCode::OK) {
                    return StatusCode::ERROR_HARDWARE_FAILURE;
                }
            }
            return StatusCode::OK;
        };

    fcc->setFEP(fep);
    fcc->setFMSNavigationInterface(fcc_fms_navigation);

    auto system_integration = createSystemIntegrationCoordinator();
    if (!system_integration ||
        !system_integration->registerAutopilotSystem(fcc, afdm) ||
        !system_integration->initialize()) {
        std::cerr << "Failed to initialize system integration coordinator" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to initialize system integration coordinator");
        return 1;
    }
    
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
    sensor_interface->enable200msValidation(true);

    SensorInterface::CrossSensorValidationConfig sensor_validation_config;
    sensor_validation_config.enableCrossSensorReasonableness =
        runtime_config.sensor_cross_reasonableness;
    sensor_validation_config.enableCorrelationAnalysis =
        runtime_config.sensor_correlation_analysis;
    sensor_validation_config.enableHealthPrediction =
        runtime_config.sensor_health_prediction;
    sensor_validation_config.enableAnomalyDetection =
        runtime_config.sensor_anomaly_detection;
    if (sensor_interface->initializeCrossSensorValidation(
            sensor_validation_config) != StatusCode::OK) {
        std::cerr << "Failed to initialize sensor anomaly detection" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to initialize sensor anomaly detection");
        return 1;
    }
    AP_LOG_INFO(Subsystem::GENERAL,
                "Sensor anomaly detection initialized for active path");

    std::shared_ptr<MaintenanceComputerInterface> maintenance_interface(
        createMaintenanceComputerInterface());
    std::shared_ptr<autopilot::SensorHealthMaintenanceInterface>
        sensor_health_maintenance_interface(
            autopilot::createSensorHealthMaintenanceInterface());
    const StatusCode sensor_health_reporting_status =
        initializeApplicationSensorHealthReporting(
            *sensor_interface,
            maintenance_interface,
            sensor_health_maintenance_interface,
            MaintenanceComputerConfig{},
            autopilot::SensorHealthMaintenanceConfig{});
    if (sensor_health_reporting_status != StatusCode::SUCCESS) {
        std::cerr << "Failed to initialize sensor health reporting" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to initialize sensor health reporting");
        return 1;
    }
    AP_LOG_INFO(Subsystem::GENERAL,
                "Sensor health reporting connected to maintenance data system");

    if (simulation_mode && !sensor_interface->checkDALARedundancyCompliance()) {
        std::cerr << "Application sensor redundancy check failed" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Application sensor redundancy check failed");
        return 1;
    }

    if (!sensor_interface->checkBusSensorRedundancyCompliance()) {
        std::cerr << "Application bus sensor redundancy check failed" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Application bus sensor redundancy check failed");
        return 1;
    }

    AP_LOG_INFO(Subsystem::GENERAL,
                "Registered air data sensors: " +
                    std::to_string(sensor_interface->getValidAirDataSensorCount()));
    AP_LOG_INFO(Subsystem::GENERAL,
                "Registered inertial sensors: " +
                    std::to_string(sensor_interface->getValidInertialSensorCount()));
    AP_LOG_INFO(Subsystem::GENERAL,
                "Registered bus sensor sources: " +
                    std::to_string(sensor_interface->getRegisteredBusSensorSourceCount()));
    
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

    fep->setRedundantMonitoringEnabled(true);
    if (!fep->isRedundantMonitoringAvailable()) {
        std::cerr << "Failed to initialize redundant FEP monitoring" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to initialize redundant FEP monitoring");
        return 1;
    }
    AP_LOG_INFO(Subsystem::GENERAL,
                "Redundant FEP monitoring is active on two independent sensor paths");
    
    if (sps->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize stall protection system" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize stall protection system");
        return 1;
    }

    if (fep_sps_coordinator->initialize() != StatusCode::OK ||
        !fep_sps_coordinator->isInitialized()) {
        std::cerr << "Failed to register FEP and stall protection coordination" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to register FEP and stall protection coordination");
        return 1;
    }
    fcc->setFEPStallProtectionCoordinator(fep_sps_coordinator);
    
    if (afdm->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize autopilot flight director" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize autopilot flight director");
        return 1;
    }

    if (fcc_fms_navigation->initialize() != StatusCode::OK ||
        fcc_fms_navigation->connectFMSInterface(fms) != StatusCode::OK) {
        std::cerr << "Failed to initialize FCC FMS navigation interface" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to initialize FCC FMS navigation interface");
        return 1;
    }

    if (!cockpit_display_status_interface || !cockpit_display_bus ||
        cockpit_display_bus->initialize() != StatusCode::OK ||
        cockpit_display_status_interface->initialize(cockpit_display_status_config) !=
            StatusCode::OK) {
        std::cerr << "Failed to initialize cockpit display status path" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to initialize cockpit display status path");
        return 1;
    }

    cockpit_display_status_interface->setARINC429Interface(cockpit_display_bus);
    if (cockpit_display_status_interface->performBuiltInTest() != StatusCode::OK) {
        std::cerr << "Cockpit display status built in test failed" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Cockpit display status built in test failed");
        return 1;
    }

    fcc->setCockpitDisplayStatusInterface(cockpit_display_status_interface);

    if (fcc->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize flight control computer" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize flight control computer");
        return 1;
    }

    if (multi_fcc_architecture->startAll() != StatusCode::SUCCESS) {
        std::cerr << "Failed to start independent FCC channels" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to start independent FCC channels");
        return 1;
    }

    if (!arinc_sensor_adapter || !primary_sensor_bus || !secondary_sensor_bus ||
        primary_sensor_bus->initialize() != StatusCode::OK ||
        secondary_sensor_bus->initialize() != StatusCode::OK ||
        arinc_sensor_adapter->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize ARINC sensor input path" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize ARINC sensor input path");
        return 1;
    }

    const bool primary_bus_simulated =
        primary_sensor_bus->usesSimulationBackend();
    const bool secondary_bus_simulated =
        secondary_sensor_bus->usesSimulationBackend();
    if (primary_bus_simulated != simulation_mode ||
        secondary_bus_simulated != simulation_mode ||
        !primary_sensor_bus->isHealthy() || !secondary_sensor_bus->isHealthy()) {
        std::cerr << "ARINC sensor bus hardware mode or health check failed" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "ARINC sensor bus hardware mode or health check failed");
        return 1;
    }

    AP_LOG_INFO(Subsystem::GENERAL,
                "Connecting configured primary and secondary sensor buses");
    if (arinc_sensor_adapter->connectARINC429Interface(
            runtime_config.primary_sensor_bus, primary_sensor_bus) != StatusCode::OK ||
        arinc_sensor_adapter->connectARINC429Interface(
            runtime_config.secondary_sensor_bus, secondary_sensor_bus) != StatusCode::OK ||
        arinc_sensor_adapter->connectSensorInterface(sensor_interface) != StatusCode::OK ||
        arinc_sensor_adapter->connectFCC(fcc) != StatusCode::OK) {
        std::cerr << "Failed to connect ARINC sensor input path" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to connect ARINC sensor input path");
        return 1;
    }

    if (!sensor_interface->checkBusSensorRedundancyCompliance(
            {runtime_config.primary_sensor_bus,
             runtime_config.secondary_sensor_bus})) {
        std::cerr << "Connected ARINC sensor paths do not satisfy redundancy requirements"
                  << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Connected ARINC sensor paths do not satisfy redundancy requirements");
        return 1;
    }

    AP_LOG_INFO(Subsystem::GENERAL, "ARINC sensor adapter connected to sensor interface");

    AP_LOG_INFO(Subsystem::GENERAL, "Creating MCP AFDX hardware interface");
    auto mcp_afdx_hal_unique = autopilot::hal::create_afdx_hal(
        runtime_config.afdx_device);
    AP_LOG_INFO(Subsystem::GENERAL, "MCP AFDX hardware interface created");
    if (!mcp_afdx_hal_unique ||
        mcp_afdx_hal_unique->initialize() !=
            autopilot::hal::HALStatusCode::SUCCESS ||
        mcp_afdx_hal_unique->is_simulated() != simulation_mode) {
        std::cerr << "Failed to initialize MCP network interface" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to initialize MCP network interface");
        return 1;
    }
    AP_LOG_INFO(Subsystem::GENERAL, "MCP AFDX hardware interface initialized");
    auto mcp_afdx_hal = std::shared_ptr<autopilot::hal::AFDXHAL>(
        mcp_afdx_hal_unique.release(), [](autopilot::hal::AFDXHAL* interface) {
            interface->deinitialize();
            delete interface;
        });
    auto cockpit_display_driver = std::shared_ptr<ARINC664DisplayDriver>(
        createARINC664DisplayDriver());
    if (!cockpit_display_driver ||
        cockpit_display_driver->initialize(ARINC664DisplayConfig{}, mcp_afdx_hal) !=
            StatusCode::SUCCESS) {
        std::cerr << "Failed to initialize MCP input driver" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to initialize MCP input driver");
        return 1;
    }
    cockpit_display_driver->setCockpitDisplayStatusInterface(
        cockpit_display_status_interface);

    pilot_interfaces::CockpitDisplayCoordinator cockpit_display;
    cockpit_display.initialize(
        afdm.get(),
        sensor_interface.get(),
        fep.get(),
        fms.get(),
        navigation_database.get(),
        nullptr,
        nullptr,
        warning_system.get(),
        sps);
    if (!cockpit_display.connectDisplayOutput(cockpit_display_driver) ||
        !cockpit_display.connectMCPInputDriver(cockpit_display_driver) ||
        cockpit_display_driver->start() != StatusCode::SUCCESS) {
        std::cerr << "Failed to activate MCP input path" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to activate MCP input path");
        cockpit_display_driver->stop();
        cockpit_display.disconnectDisplayOutput();
        cockpit_display.disconnectMCPInputDriver();
        cockpit_display_driver->shutdown();
        return 1;
    }
    auto nd_configuration = cockpit_display.getND()->getConfiguration();
    nd_configuration.show_weather = runtime_config.navigation_weather_visible;
    cockpit_display.getND()->setConfiguration(nd_configuration);
    AP_LOG_INFO(Subsystem::GENERAL,
                "MCP PFD ND and audio interfaces connected to active runtime");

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
    arinc653_health_config.enable_automatic_recovery =
        runtime_config.automatic_partition_recovery;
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
    
    if (simulation_mode &&
        transmitSimulationSensorData() != StatusCode::OK) {
        std::cerr << "Failed to transmit initial sensor data" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to transmit initial sensor data");
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    if (arinc_sensor_adapter->startReception() != StatusCode::OK) {
        std::cerr << "Failed to start ARINC sensor input path" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to start ARINC sensor input path");
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    const std::array<std::shared_ptr<avionics::ARINC429Interface>, 2>
        active_sensor_buses = {primary_sensor_bus, secondary_sensor_bus};
    if (!waitForSensorInputReady(*arinc_sensor_adapter, active_sensor_buses)) {
        std::cerr << "Required redundant sensor data is not ready" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Required redundant sensor data is not ready");
        arinc_sensor_adapter->stopReception();
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    constexpr auto maximum_fusion_pipeline_age = std::chrono::milliseconds(50);
    const std::array<std::string, 2> fusion_source_ids = {
        runtime_config.primary_sensor_bus,
        runtime_config.secondary_sensor_bus};
    const auto collect_independent_fusion_inputs = [&]() {
        std::vector<DataFusionManager::SensorChannelInput> source_inputs;
        source_inputs.reserve(fusion_source_ids.size());
        const auto now = std::chrono::steady_clock::now();
        for (const std::string& source_id : fusion_source_ids) {
            DataFusionManager::SensorChannelInput channel;
            channel.source_id = source_id;
            channel.sensor_data.fusion_metadata.source_id = source_id;
            const auto source_data =
                arinc_sensor_adapter->getValidatedSensorDataForSource(source_id);
            if (source_data) {
                channel.sensor_data = *source_data;
                channel.valid = source_data->timestamp != TimePoint() &&
                    now >= source_data->timestamp &&
                    now - source_data->timestamp < maximum_fusion_pipeline_age;
            }
            source_inputs.push_back(std::move(channel));
        }
        return source_inputs;
    };
    const std::vector<DataFusionManager::SensorChannelInput>
        initial_fusion_inputs = collect_independent_fusion_inputs();
    const auto initial_fusion_time = std::chrono::steady_clock::now();
    bool initial_fusion_inputs_fresh = initial_fusion_inputs.size() == 2;
    TimePoint initial_fusion_timestamp{};
    for (const auto& channel : initial_fusion_inputs) {
        initial_fusion_inputs_fresh = initial_fusion_inputs_fresh && channel.valid;
        if (channel.valid) {
            initial_fusion_timestamp = std::max(
                initial_fusion_timestamp, channel.sensor_data.timestamp);
        }
    }
    initial_fusion_inputs_fresh = initial_fusion_inputs_fresh &&
        initial_fusion_timestamp != TimePoint() &&
        initial_fusion_time >= initial_fusion_timestamp &&
        initial_fusion_time - initial_fusion_timestamp <
            maximum_fusion_pipeline_age;
    const StatusCode initial_fusion_status = initial_fusion_inputs_fresh
        ? data_fusion->updateWithIndependentSources(initial_fusion_inputs)
        : StatusCode::ERROR_TIMING_VIOLATION;
    if (initial_fusion_status != StatusCode::OK ||
        !data_fusion->isLatestPublishedStateFresh(
            maximum_fusion_pipeline_age)) {
        std::cerr << "Failed to publish an initial fresh fused aircraft state"
                  << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to publish an initial fresh fused aircraft state");
        arinc_sensor_adapter->stopReception();
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    if (!initializeRTOS()) {
        std::cerr << "Failed to initialize deterministic RTOS runtime" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to initialize deterministic RTOS runtime");
        arinc_sensor_adapter->stopReception();
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    auto& rtos_scheduler = getAutopilotRTOSScheduler();
    TimePoint last_fused_sensor_timestamp = initial_fusion_timestamp;
    StatusCode previous_fusion_status = StatusCode::OK;
    const TaskRegistrationStatus fusion_task_registration =
        rtos_scheduler.registerTaskFunction("data_fusion", [&]() {
            const auto source_inputs = collect_independent_fusion_inputs();
            TimePoint newest_source_timestamp{};
            for (const auto& channel : source_inputs) {
                if (channel.valid) {
                    newest_source_timestamp = std::max(
                        newest_source_timestamp, channel.sensor_data.timestamp);
                }
            }
            if (newest_source_timestamp <= last_fused_sensor_timestamp) {
                return;
            }

            last_fused_sensor_timestamp = newest_source_timestamp;
            const auto fusion_start_time = std::chrono::steady_clock::now();
            const bool input_is_fresh =
                newest_source_timestamp != TimePoint() &&
                fusion_start_time >= newest_source_timestamp &&
                fusion_start_time - newest_source_timestamp <
                    maximum_fusion_pipeline_age;
            const StatusCode fusion_status = input_is_fresh
                ? data_fusion->updateWithIndependentSources(source_inputs)
                : StatusCode::ERROR_TIMING_VIOLATION;

            if (fusion_status != previous_fusion_status) {
                if (fusion_status != StatusCode::OK) {
                    AP_LOG_ERROR(Subsystem::GENERAL,
                                 "Scheduled aircraft state fusion failed with status " +
                                     std::to_string(static_cast<int>(fusion_status)));
                }
                previous_fusion_status = fusion_status;
            }

            if (fusion_status == StatusCode::OK) {
                const auto fusion_completion_time =
                    std::chrono::steady_clock::now();
                if (fusion_completion_time < newest_source_timestamp ||
                    fusion_completion_time - newest_source_timestamp >=
                        maximum_fusion_pipeline_age) {
                    AP_LOG_CRITICAL(Subsystem::GENERAL,
                                    "Scheduled fused state exceeded the 50 ms sensor pipeline limit");
                }
            }
        });
    if (fusion_task_registration != TaskRegistrationStatus::SUCCESS) {
        std::cerr << "Failed to register the data fusion task with the RTOS scheduler"
                  << std::endl;
        AP_LOG_CRITICAL(Subsystem::RTOS,
                        "Failed to register the data fusion task with the RTOS scheduler");
        arinc_sensor_adapter->stopReception();
        stopRTOS();
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    const auto unregister_data_fusion_task = [&]() {
        if (!rtos_scheduler.unregisterTaskFunction("data_fusion")) {
            AP_LOG_WARNING(Subsystem::RTOS,
                           "Data fusion task callback was not registered during shutdown");
        }
    };

    if (fcc->startWithRTOS() != StatusCode::OK) {
        std::cerr << "Failed to start flight control computer" << std::endl;
        arinc_sensor_adapter->stopReception();
        unregister_data_fusion_task();
        stopRTOS();
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    if (afdm->registerWithScheduler() != StatusCode::OK) {
        std::cerr << "Failed to register flight director tasks with the active scheduler"
                  << std::endl;
        AP_LOG_CRITICAL(Subsystem::AUTOPILOT_DIRECTOR,
                        "Failed to register flight director tasks with the active scheduler");
        unregister_data_fusion_task();
        fcc->stop();
        stopRTOS();
        arinc_sensor_adapter->stopReception();
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    if (cockpit_display_status_interface->start() != StatusCode::OK) {
        std::cerr << "Failed to start cockpit display status path" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to start cockpit display status path");
        unregister_data_fusion_task();
        fcc->stop();
        stopRTOS();
        arinc_sensor_adapter->stopReception();
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    const double application_update_rate_hz = runtime_config.fcc_update_rate_hz;
    const auto application_update_period =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / application_update_rate_hz));

    std::atomic<bool> simulation_source_running{simulation_mode};
    std::thread simulation_source_thread;
    if (simulation_mode) {
        simulation_source_thread = std::thread([&]() {
#if defined(__APPLE__)
        pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif
        auto next_transmission = std::chrono::steady_clock::now();
        const auto source_period = application_update_period;

        while (simulation_source_running.load()) {
            if (transmitSimulationSensorData() != StatusCode::OK) {
                std::cerr << "ARINC sensor source transmission failed" << std::endl;
                AP_LOG_ERROR(Subsystem::GENERAL, "ARINC sensor source transmission failed");
                simulation_source_running.store(false);
                break;
            }

            next_transmission += source_period;
            std::this_thread::sleep_until(next_transmission);
        }
        });
    }
    
    std::cout << "All components initialized and started successfully." << std::endl;
    std::cout << "Autopilot System is now running..." << std::endl;
    
    const auto application_integration_period = application_update_period;
    const double loop_period_seconds =
        std::chrono::duration<double>(application_integration_period).count();
    auto next_integration_time = std::chrono::steady_clock::now();
    auto next_display_update_time = next_integration_time;
    auto next_status_report_time = next_integration_time;
    const auto sensor_health_update_interval =
        sensor_health_maintenance_interface->getConfig().health_update_interval;
    auto next_sensor_health_update_time =
        next_integration_time + sensor_health_update_interval;
    auto last_display_update_time = next_integration_time;
    std::uint64_t integration_cycle = 0U;
    PilotControlInputAdapter pilot_control_input_adapter;

    while (shutdown_requested == 0) {
        if (simulation_mode && !simulation_source_running.load()) {
            AP_LOG_CRITICAL(Subsystem::GENERAL,
                            "Simulation sensor source stopped unexpectedly");
            break;
        }

        const auto cycle_start_time = std::chrono::steady_clock::now();
        if (cycle_start_time >= next_sensor_health_update_time) {
            const StatusCode health_update_status =
                sensor_health_maintenance_interface->updatePeriodicHealthStatus();
            if (health_update_status != StatusCode::SUCCESS) {
                AP_LOG_WARNING_FMT(
                    Subsystem::GENERAL,
                    "Sensor health status update to maintenance failed: %d",
                    static_cast<int>(health_update_status));
            }
            next_sensor_health_update_time =
                cycle_start_time + sensor_health_update_interval;
        }

        if (cycle_start_time >= next_status_report_time) {
            std::cout << "\nApplication update cycle " << (integration_cycle + 1U)
                      << ":" << std::endl;
        }
        
        // Print aircraft type specific information
        if (integration_cycle == 0U) {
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
        
        const auto state_publication = data_fusion->getLatestPublishedState();
        if (!state_publication ||
            !data_fusion->isLatestPublishedStateFresh(
                maximum_fusion_pipeline_age)) {
            AP_LOG_CRITICAL(Subsystem::GENERAL,
                            "No fresh authoritative aircraft state is available");
            afdm->disengageAutopilot();
            break;
        }

        const AircraftState& fused_state = state_publication->state;

        for (const ReceivedDisplayMessage& message :
             cockpit_display_driver->receiveMessages(std::chrono::milliseconds(0))) {
            const PilotControlInputUpdateStatus input_status =
                pilot_control_input_adapter.apply(message);
            if (input_status == PilotControlInputUpdateStatus::INVALID &&
                message.type == DisplayMessageType::PILOT_INPUT &&
                message.crc_valid && message.sequence_valid) {
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                               "Rejected pilot control input outside the protocol range");
            }
        }

        const ControlCommands pilot_input =
            pilot_control_input_adapter.getControlCommands();

        const StatusCode pilot_input_status = fcc->setPilotInputs(pilot_input);
        if (pilot_input_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "FCC pilot input update failed");
        }

        const StatusCode snapshot_status =
            afdm->updateScheduledInputSnapshot(fused_state, pilot_input);
        if (snapshot_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::AUTOPILOT_DIRECTOR,
                         "Flight director input snapshot update failed");
        }

        warning_system->update(loop_period_seconds);

        const auto display_update_now = std::chrono::steady_clock::now();
        if (display_update_now >= next_display_update_time) {
            if (fms->getFMSStatus().flight_plan_active &&
                afdm->updateFMSGuidance(fused_state) != StatusCode::OK) {
                AP_LOG_WARNING(Subsystem::GENERAL, "FMS guidance update failed");
            }
            const double display_update_period_seconds =
                std::chrono::duration<double>(
                    display_update_now - last_display_update_time).count();
            cockpit_display.update(display_update_period_seconds);
            viz_manager.update(
                fused_state,
                fcc->getControlCommands(),
                fcc.get(),
                fep.get(),
                sensor_interface.get());
            last_display_update_time = display_update_now;
            next_display_update_time =
                display_update_now + runtime_config.display_status_interval;
        }

        // Pass override state from AFD to FCC for proper command blending
        fcc->setPilotOverrideState(
            afdm->isPilotOverrideActive(),
            afdm->isGracefulTransitionInProgress(),
            afdm->isPilotOverrideActive() ? 1.0 : (afdm->isGracefulTransitionInProgress() ? 0.5 : 0.0)
        );

        if (std::chrono::steady_clock::now() >= next_status_report_time) {
            const ControlCommands commands = fcc->getControlCommands();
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
        
            StickShakerStatus shaker_status = sps->getStickShakerStatus();
            StickPusherStatus pusher_status = sps->getStickPusherStatus();
        
            std::cout << "Stick Shaker: " << (shaker_status.active ? "ACTIVE" : "Inactive")
                     << " (Intensity: " << shaker_status.intensity << ")" << std::endl;
            std::cout << "Stick Pusher: " << (pusher_status.active ? "ACTIVE" : "Inactive")
                     << " (Normalized command: " << pusher_status.force_command_normalized
                     << ", commanded force: " << pusher_status.commanded_force_newtons.value
                     << " N)" << std::endl;
        
            std::vector<ActiveWarning> active_warnings = warning_system->getActiveWarnings();
            if (!active_warnings.empty()) {
                std::cout << "Active Warnings:" << std::endl;
                for (const auto& warning : active_warnings) {
                    std::cout << "  [" << warningPriorityToString(warning.config.priority) << "] "
                             << warning.config.message << std::endl;
                }
            }
        
            std::cout << "Control Commands:" << std::endl;
            std::cout << "  Elevator: " << commands.elevator << std::endl;
            std::cout << "  Aileron: " << commands.aileron << std::endl;
            std::cout << "  Rudder: " << commands.rudder << std::endl;
            std::cout << "  Throttle: " << commands.throttle << std::endl;
            next_status_report_time = std::chrono::steady_clock::now() +
                                      std::chrono::seconds(5);
        }
        
        ++integration_cycle;
        next_integration_time += application_integration_period;
        const auto now = std::chrono::steady_clock::now();
        if (next_integration_time <= now) {
            next_integration_time = now + application_integration_period;
        }
        std::this_thread::sleep_until(next_integration_time);
    }

    simulation_source_running.store(false);
    if (simulation_source_thread.joinable()) {
        simulation_source_thread.join();
    }

    unregister_data_fusion_task();
    arinc_sensor_adapter->stopReception();

    // Stop the FCC
    const StatusCode fcc_stop_status = fcc->stop();
    if (fcc_stop_status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC did not stop cleanly");
    }
    if (!stopRTOS()) {
        AP_LOG_ERROR(Subsystem::RTOS,
                     "RTOS runtime did not stop cleanly");
    }
    cockpit_display_driver->stop();
    cockpit_display.disconnectDisplayOutput();
    cockpit_display.disconnectMCPInputDriver();
    cockpit_display_status_interface->stop();
    cockpit_display_status_interface->shutdown();
    cockpit_display_bus->shutdown();
    cockpit_display_driver->shutdown();
    afdm_fcc_command_interface->shutdown();
    fcc->disconnectARINC653HealthMonitor();
    arinc653_health_monitor.stop();

    sensor_interface->setSensorHealthReportCallback({});
    if (sensor_health_maintenance_interface->shutdown() != StatusCode::SUCCESS) {
        AP_LOG_WARNING(Subsystem::GENERAL,
                       "Sensor health maintenance interface did not shut down cleanly");
    }
    if (maintenance_interface->shutdown() != StatusCode::SUCCESS) {
        AP_LOG_WARNING(Subsystem::GENERAL,
                       "Maintenance computer interface did not shut down cleanly");
    }
    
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
