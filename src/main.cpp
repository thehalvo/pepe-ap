#include "periodic_release.h"
#include "flight_control_computer.h"
#include "fcc_control_warning.h"
#include "fep_monitor_warnings.h"
#include "application_fcc.h"
#include "director_process.h"
#include "fcc_command_process.h"
#include "production_hardware_providers.h"
#include "fcc_certification_manager.h"
#include "multi_fcc_hardware_architecture.h"
#include "afdm_fcc_command_interface.h"
#include "fcc_fms_navigation_interface.h"
#include "autopilot_flight_director.h"
#include "application_sensor_registration.h"
#include "arinc429_ins_gps_labels.h"
#include "arinc429_aircraft_configuration_codec.h"
#include "arinc429_air_data_labels.h"
#include "arinc429_sensor_input_adapter.h"
#include "arinc_429_interface.h"
#include "sensor_interface.h"
#include "sensor_fusion_metadata.h"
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
#include "flight_envelope_calculator.h"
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
#include "warning_system.h"
#include "visualization.h"
#include "error_management.h"
#include "logger.h"
#include "rtos_integration.h"
#include "autopilot_rtos_scheduler.h"
#include <array>
#include <cmath>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cerrno>
#include <cstdlib>
#include <cstdint>
#include <fcntl.h>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <system_error>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <unistd.h>
#if defined(__APPLE__)
#include <pthread.h>
#endif

using namespace ap;

namespace {

bool initializeApplicationRTOS(bool simulation_mode) {
    if (simulation_mode) return initializeRTOS();
    try {
        auto platform = autopilot::hal::platform::PlatformHALProviderRegistry::get();
        auto factory = platform ? platform->get_rtos_factory() : nullptr;
        if (!factory) {
            AP_LOG_CRITICAL(Subsystem::RTOS, "Board did not provide a partitioned RTOS");
            return false;
        }
        auto config = RTOSIntegrationManager::getDefaultConfig();
        config.require_partitioning = true;
        return getRTOSIntegrationManager().initialize(config, *factory);
    } catch (...) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "Board RTOS initialization raised an exception");
        return false;
    }
}

volatile std::sig_atomic_t shutdown_requested = 0;

void requestShutdown(int) {
    shutdown_requested = 1;
}

struct SimulationSensorSource {
    std::atomic<bool> running{false};
    std::thread worker;

    void stop() {
        running.store(false);
        if (worker.joinable()) {
            worker.join();
        }
    }

    ~SimulationSensorSource() { stop(); }
};

double simulatedCruiseIndicatedAirspeed(double cruise_knots, double seconds) {
    constexpr double pi = 3.14159265358979323846;
    constexpr double speed_frequency = 2.0 * pi / 12.0;
    return cruise_knots + 2.5 * std::sin(speed_frequency * seconds);
}

SensorData makeSimulatedCruiseReference(TimePoint timestamp,
                                        TimePoint simulation_started,
                                        double cruise_knots) {
    SensorData reference;
    const double seconds = std::chrono::duration<double>(
        timestamp - simulation_started).count();
    const double indicated_airspeed =
        simulatedCruiseIndicatedAirspeed(cruise_knots, seconds);
    reference.timestamp = timestamp;
    reference.state.timestamp = timestamp;
    reference.state.airspeed = indicated_airspeed;
    reference.airspeed_knots = indicated_airspeed;
    reference.airspeed_valid = true;
    reference.origin = SensorDataOrigin::DIRECT_SENSOR_CHANNEL;
    prepareSensorFusionMetadata(reference, "SIMULATED_REFERENCE_INSTRUMENT");
    return reference;
}

// Replay a shallow cruise oscillation through the same receiver used by the aircraft.
// Both buses sample the same trajectory with separate pressure measurement errors.
StatusCode transmitSimulatedCruiseSample(avionics::ARINC429Interface& bus,
                                         const FlightEnvelopeCalculator& envelope,
                                         TimePoint acquired, double seconds,
                                         double cruise_knots, bool secondary) {
    using avionics::ARINC429Label;
    using avionics::ARINC429Word;
    namespace encode = avionics::arinc429_utils;
    constexpr double pi = 3.14159265358979323846;
    constexpr double feet_per_knot_second = 1852.0 / (3600.0 * 0.3048);
    constexpr double speed_frequency = 2.0 * pi / 12.0;
    constexpr double height_frequency = 2.0 * pi / 20.0;
    constexpr double latitude = 40.0;
    constexpr double aoa = 3.0;
    const double indicated_airspeed =
        simulatedCruiseIndicatedAirspeed(cruise_knots, seconds);
    const double ground_speed = indicated_airspeed;
    const double distance_nm = (cruise_knots * seconds +
        2.5 * (1.0 - std::cos(speed_frequency * seconds)) / speed_frequency) / 3600.0;
    const double longitude = std::remainder(
        -74.0 + distance_nm / (60.0 * std::cos(latitude * pi / 180.0)), 360.0);
    const double altitude = 10000.0 + 18.0 * std::sin(height_frequency * seconds);
    const double vertical_fps = 18.0 * height_frequency * std::cos(height_frequency * seconds);
    const double horizontal_fps = ground_speed * feet_per_knot_second;
    const double pitch = aoa + std::atan2(vertical_fps, horizontal_fps) * 180.0 / pi;
    const double vertical_acceleration = -height_frequency * height_frequency * (altitude - 10000.0);
    const double horizontal_acceleration =
        2.5 * speed_frequency * std::cos(speed_frequency * seconds) * feet_per_knot_second;
    const double pitch_rate = (horizontal_fps * vertical_acceleration -
        vertical_fps * horizontal_acceleration) /
        (horizontal_fps * horizontal_fps + vertical_fps * vertical_fps) * 180.0 / pi;

    const double phase = secondary ? pi / 2.0 : 0.0;
    const double airspeed_error = 0.16 * std::sin(2.0 * pi * 1.37 * seconds + phase);
    const double altitude_error = 0.32 * std::sin(2.0 * pi * 1.63 * seconds + phase);
    const auto scaledWord = [](auto label, double value, float scale) {
        ARINC429Word word;
        word.setLabel(static_cast<uint8_t>(label));
        word.setData(avionics::ARINC429Interface::encodeFloatToARINC429(
            static_cast<float>(value), scale));
        word.setSSM(static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
        word.calculateParity();
        return word;
    };
    ARINC429GPSCoordinateCodec::PositionWords position;
    if (!ARINC429GPSCoordinateCodec::encodePosition(latitude, longitude, position)) {
        return StatusCode::INVALID_PARAMETER;
    }
    ARINC429GPSWord accuracy;
    accuracy.setLabel(arinc429_gps_labels::GPS_HPL);
    accuracy.setProtectionLevels(5.0, 0.0);
    accuracy.setSSM(static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
    accuracy.calculateParity();
    ARINC429INSWord vertical_velocity;
    vertical_velocity.setLabel(arinc429_ins_labels::INS_VERTICAL_VELOCITY);
    vertical_velocity.setVerticalSpeedFpm(vertical_fps * 60.0);
    vertical_velocity.setSSM(static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
    vertical_velocity.calculateParity();
    ARINC429INSWord normal_acceleration;
    normal_acceleration.setLabel(arinc429_ins_labels::INS_BODY_NORMAL_ACCEL);
    normal_acceleration.setAccelerationG(1.0 + vertical_acceleration / 32.174);
    normal_acceleration.setSSM(static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
    normal_acceleration.calculateParity();

    ap::arinc429_aircraft_configuration::ConfigurationStatus configuration;
    uint32_t configuration_payload = 0U;
    if (!ap::arinc429_aircraft_configuration::ProjectV1::encode(
            configuration, configuration_payload)) {
        return StatusCode::INVALID_PARAMETER;
    }
    ARINC429Word configuration_status;
    configuration_status.setLabel(
        static_cast<uint8_t>(ARINC429Label::CONFIGURATION_STATUS));
    configuration_status.setData(configuration_payload);
    configuration_status.setSSM(
        static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
    configuration_status.calculateParity();

    const double mach = (indicated_airspeed + airspeed_error) / envelope.machToIAS(1.0, altitude);
    if (!std::isfinite(mach) || mach < ARINC429AirDataValidityRequirements::MIN_MACH ||
        mach > ARINC429AirDataValidityRequirements::MAX_MACH) {
        return StatusCode::INVALID_PARAMETER;
    }
    ARINC429Word mach_word;
    mach_word.setLabel(static_cast<uint8_t>(ARINC429Label::MACH_NUMBER));
    mach_word.setData(arinc429_air_data_utils::encodeMach(mach));
    mach_word.setSSM(static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
    mach_word.calculateParity();

    constexpr float velocity_scale =
        static_cast<float>(1.0 / ARINC429INSGPSScaling::VELOCITY_COMPONENT_SCALE_KTS);
    std::array<ARINC429Word, avionics::transport_timing::sensor_frame_words> words{{
        encode::encodeAirspeed(indicated_airspeed + airspeed_error),
        mach_word,
        encode::encodeAltitude(altitude + altitude_error),
        encode::encodeAttitude(pitch, ARINC429Label::PITCH_ANGLE),
        encode::encodeAttitude(0.0, ARINC429Label::ROLL_ANGLE),
        encode::encodeAttitude(90.0, ARINC429Label::MAGNETIC_HEADING),
        encode::encodeAngleOfAttack(aoa),
        encode::encodeVerticalSpeed(vertical_fps * 60.0),
        scaledWord(ARINC429Label::PITCH_RATE, pitch_rate, 1.0F),
        scaledWord(ARINC429Label::ROLL_RATE, 0.0, 1.0F),
        scaledWord(ARINC429Label::YAW_RATE, 0.0, 1.0F),
        normal_acceleration,
        scaledWord(ARINC429Label::GROUND_SPEED, ground_speed, 1.0F),
        position[0], position[1], position[2], position[3],
        accuracy,
        scaledWord(arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY, 0.0, velocity_scale),
        scaledWord(arinc429_ins_labels::INS_EAST_WEST_VELOCITY, ground_speed, velocity_scale),
        vertical_velocity,
        configuration_status
    }};
    for (auto& word : words) {
        word.timestamp = acquired;
        const auto status = bus.transmitWord(word);
        if (status != StatusCode::OK) return status;
    }
    return StatusCode::OK;
}

bool waitForSensorInputReady(
    avionics::ARINC429SensorInputAdapter& adapter,
    const SensorInterface& sensors,
    const std::array<std::shared_ptr<avionics::ARINC429Interface>, 2>& buses,
    const std::array<std::string, 2>& source_ids) {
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
            mapping.sensor_data.state.normal_acceleration_valid &&
            mapping.normal_acceleration_from_arinc &&
            mapping.airspeed_from_arinc && mapping.altitude_from_arinc &&
            mapping.attitude_from_arinc && mapping.aoa_from_arinc &&
            mapping.rates_from_arinc && mapping.heading_from_arinc;

        const auto acquisition = adapter.acquireForFusion();
        const auto now = std::chrono::steady_clock::now();
        const auto source_ready = [&](std::size_t index) {
            const auto& sample = (*acquisition)[index];
            return sample.fusion_metadata.valid &&
                   sample.state.normal_acceleration_valid &&
                   sample.state.aircraft_configuration_valid &&
                   sample.fusion_metadata.source_id == source_ids[index] &&
                   AircraftStatePublisher::isFreshSensorSample(sample, now);
        };
        const bool independent_sources_ready = acquisition &&
            acquisition->size() == source_ids.size() && source_ready(0) && source_ready(1);

        if (buses_healthy && compliance.all_labels_receiving &&
            compliance.data_valid && compliance.redundant_sources_available &&
            critical_data_valid && independent_sources_ready &&
            sensors.isRuntimeBusSensorRedundancyCompliant()) {
            return true;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    } while (std::chrono::steady_clock::now() < deadline);

    return false;
}

enum class ProcessRole {
    INTEGRATED,
    DIRECTOR,
    FCC_COMMAND
};

struct ProcessLaunch {
    ProcessRole role = ProcessRole::INTEGRATED;
    int command_descriptor = -1;
    int auxiliary_descriptor = -1;
    int aircraft_argument_index = 1;
    bool valid = true;
};

bool parseDescriptor(const char* argument, int& descriptor) {
    if (!argument || argument[0] == '\0') return false;
    errno = 0;
    char* end = nullptr;
    const long value = std::strtol(argument, &end, 10);
    if (errno != 0 || end == argument || *end != '\0' || value < 3 ||
        value > std::numeric_limits<int>::max() || fcntl(static_cast<int>(value), F_GETFD) < 0) {
        return false;
    }
    descriptor = static_cast<int>(value);
    return true;
}

ProcessLaunch parseProcessLaunch(int argc, char** argv) {
    ProcessLaunch result;
    if (argc < 2) return result;
    const std::string role = argv[1];
    if (role != "director_process" && role != "fcc_command_process") return result;
    result.role = role == "director_process" ? ProcessRole::DIRECTOR : ProcessRole::FCC_COMMAND;
    if (argc != 4 && argc != 5) {
        result.valid = false;
        return result;
    }
    if (!parseDescriptor(argv[2], result.command_descriptor) ||
        !parseDescriptor(argv[3], result.auxiliary_descriptor) ||
        result.command_descriptor == result.auxiliary_descriptor) {
        result.valid = false;
        return result;
    }
    result.aircraft_argument_index = 4;
    return result;
}

}

/**
 * @brief Main entry point for Pepe Autopilot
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

    std::cout << "Starting Pepe Autopilot..." << std::endl;
    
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
    
    const ProcessLaunch process_launch = parseProcessLaunch(argc, argv);
    if (!process_launch.valid) {
        std::cerr << "Invalid application process role arguments" << std::endl;
        return 1;
    }
    AircraftType selected_type = AircraftType::GENERIC_NARROW_BODY;
    std::string aircraft_profile;
    const int aircraft_argument_index = process_launch.aircraft_argument_index;
    
    // Parse command line arguments for aircraft type
    if (argc > aircraft_argument_index) {
        std::string arg = argv[aircraft_argument_index];
        if (arg.size() >= 5 && arg.compare(arg.size() - 5, 5, ".json") == 0) {
            aircraft_profile = arg;
        } else if (arg == "wide_body") {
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
    const bool loaded = aircraft_profile.empty()
        ? config_manager.loadConfiguration(selected_type)
        : config_manager.loadConfigurationFromFile(aircraft_profile);
    if (!loaded) {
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
    const auto& aircraft_config = runtime_config.aircraft;
    std::string production_hardware_error;
    if (process_launch.role != ProcessRole::DIRECTOR && !simulation_mode &&
        installProductionHardwareProviders(
            createLinkedProductionFCCBoardPackage, production_hardware_error, &runtime_config) !=
            StatusCode::SUCCESS) {
        std::cerr << production_hardware_error << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL, production_hardware_error);
        return 1;
    }
    if (process_launch.role != ProcessRole::INTEGRATED) {
        using Endpoint = AFDMFCCCommandInterface::EndpointRole;
        const bool director = process_launch.role == ProcessRole::DIRECTOR;
        std::shared_ptr<AFDMFCCCommandInterface> endpoint;
        const auto adoption = AFDMFCCCommandInterface::adoptInheritedEndpoint(
            process_launch.command_descriptor,
            director ? Endpoint::DIRECTOR_PUBLISHER : Endpoint::FCC_RECEIVER,
            endpoint, AFDMFCCCommandInterface::Config{});
        close(process_launch.command_descriptor);
        if (adoption != StatusCode::OK || !endpoint || endpoint->initialize() != StatusCode::OK) {
            close(process_launch.auxiliary_descriptor);
            std::cerr << "Failed to initialize the AFDM command endpoint" << std::endl;
            return 1;
        }
        int result;
        if (director) {
            auto mode_transition_fdr =
                std::make_shared<StandardFlightDataRecorderInterface>();
            const StatusCode mode_transition_fdr_status =
                mode_transition_fdr->initialize(FDRInterfaceConfig{});
            if (mode_transition_fdr_status != StatusCode::SUCCESS ||
                !mode_transition_fdr->isHealthy()) {
                endpoint->shutdown();
                close(process_launch.auxiliary_descriptor);
                std::cerr << "Failed to initialize the director Flight Data Recorder"
                          << std::endl;
                return 1;
            }
            result = runDirectorProcess(
                aircraft_config, runtime_config.enable_arinc653_partitioning,
                endpoint, mode_transition_fdr,
                process_launch.auxiliary_descriptor, shutdown_requested);
            const StatusCode shutdown_status = mode_transition_fdr->shutdown();
            if (shutdown_status != StatusCode::OK) {
                std::cerr << "Director Flight Data Recorder shutdown failed" << std::endl;
                result = 1;
            }
        } else {
            result = runFCCCommandProcess(
                runtime_config, endpoint, process_launch.auxiliary_descriptor,
                shutdown_requested);
        }
        endpoint->shutdown();
        close(process_launch.auxiliary_descriptor);
        return result;
    }
    std::cout << "Hardware mode: "
              << (simulation_mode ? "simulation" : "production") << std::endl;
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

    // Create data fusion manager
    auto data_fusion = std::make_shared<DataFusionManager>();

    auto stick_shaker_control = std::make_shared<StickShaker>();
    
    // Create flight envelope protection
    auto fep = std::make_shared<StandardFEP>(
        aircraft_config, warning_system.get(), StandardFEP::RecoveryClock{},
        stick_shaker_control);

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
        createSPS(aircraft_config, warning_system.get(), stick_shaker_control);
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
    SPSFDRConfig sps_recorder_config;
    sps_recorder_config.background_recording = true;
    const StatusCode sps_recorder_status = standard_sps->initializeFDRIntegration(
        flight_data_recorder.get(), sps_recorder_config);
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
    if (afdm->setFlightDataRecorder(flight_data_recorder) != StatusCode::OK) {
        std::cerr << "Failed to connect AFDM mode transition recording to the Flight Data Recorder"
                  << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to connect AFDM mode transition recording to the Flight Data Recorder");
        return 1;
    }
    auto fms = std::make_shared<FMSInterface>(aircraft_config);
    auto navigation_database =
        std::make_shared<NavigationDatabaseManager>(aircraft_config);
    FCCFMSNavigationInterface::Config fcc_fms_config;
    fcc_fms_config.external_guidance_required = !simulation_mode;
    fcc_fms_config.max_data_age = std::chrono::milliseconds(100);
    fcc_fms_config.guidance_update_timeout = std::chrono::milliseconds(100);
    auto fcc_fms_navigation =
        std::make_shared<FCCFMSNavigationInterface>(fcc_fms_config);

    if (fms->configureExternalNavigationGuidance(
            !simulation_mode, fcc_fms_config.max_data_age) != StatusCode::OK) {
        std::cerr << "Failed to configure external FMS guidance authority" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to configure external FMS guidance authority");
        return 1;
    }

    if (afdm->setWarningSystem(warning_system) != StatusCode::OK ||
        afdm->initializeFMSIntegration(fms, navigation_database) != StatusCode::OK) {
        std::cerr << "Failed to connect flight director support systems" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to connect flight director support systems");
        return 1;
    }

    autopilot::arinc653::ActiveHealthMonitor arinc653_health_monitor(nullptr);

    const auto application_fcc = createApplicationFCC(runtime_config);
    if (!application_fcc) return 1;
    const auto& fcc = application_fcc->computer;
    const auto& multi_fcc_architecture = application_fcc->architecture;

    std::shared_ptr<AFDMFCCCommandInterface> afdm_fcc_command_interface;
    std::shared_ptr<AFDMFCCCommandInterface> fcc_afdm_command_interface;
    if (AFDMFCCCommandInterface::createConnectedEndpoints(
            afdm_fcc_command_interface, fcc_afdm_command_interface) != StatusCode::OK ||
        afdm_fcc_command_interface->initialize() != StatusCode::OK ||
        fcc_afdm_command_interface->initialize() != StatusCode::OK) {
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
    fcc->setAFDMCommandInterface(fcc_afdm_command_interface);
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

    const char* configuration_status_setting =
        std::getenv("AP_ARINC429_CONFIGURATION_STATUS_FORMAT");
    if (!simulation_mode && configuration_status_setting == nullptr) {
        const char* message = "Measured flap, slat and gear status required. "
            "AP_ARINC429_CONFIGURATION_STATUS_FORMAT is unspecified";
        std::cerr << message << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, message);
        return 1;
    }
    if (configuration_status_setting != nullptr &&
        std::string(configuration_status_setting) != "PROJECT_V1") {
        std::cerr << "ARINC configuration status format setting is invalid" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "ARINC configuration status format setting is invalid");
        return 1;
    }
    constexpr auto configuration_status_format =
        avionics::AircraftConfigurationStatusFormat::PROJECT_V1;
    auto arinc_sensor_adapter =
        avionics::ARINC429SensorInputAdapterFactory::createDualRedundant(
            application_fcc->sensor_sources, configuration_status_format);
    avionics::ARINC429Interface::Config primary_sensor_bus_config;
    primary_sensor_bus_config.data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
    primary_sensor_bus_config.port_name = runtime_config.primary_sensor_bus;
    primary_sensor_bus_config.synchronized_rx_timestamps =
        runtime_config.primary_sensor_timestamp == SensorTimestampMode::STEADY_US32;
    auto primary_sensor_bus = std::shared_ptr<avionics::ARINC429Interface>(
        avionics::createARINC429Interface(primary_sensor_bus_config));

    avionics::ARINC429Interface::Config secondary_sensor_bus_config;
    secondary_sensor_bus_config.data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
    secondary_sensor_bus_config.port_name = runtime_config.secondary_sensor_bus;
    secondary_sensor_bus_config.synchronized_rx_timestamps =
        runtime_config.secondary_sensor_timestamp == SensorTimestampMode::STEADY_US32;
    auto secondary_sensor_bus = std::shared_ptr<avionics::ARINC429Interface>(
        avionics::createARINC429Interface(secondary_sensor_bus_config));

    avionics::ARINC429Interface::Config fms_bus_config;
    fms_bus_config.data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
    fms_bus_config.port_name = runtime_config.fms_bus;
    auto fms_bus = std::shared_ptr<avionics::ARINC429Interface>(
        avionics::createARINC429Interface(fms_bus_config));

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

    fcc->setFEP(fep, FlightControlComputer::EnvelopeUpdates::SCHEDULED);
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
    
    if (warning_system->registerWarning(FCCControlWarning::configuration()) != StatusCode::OK) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL, "Failed to register the FCC crew alert");
        return 1;
    }

    WarningConfig fusion_degraded_warning{};
    fusion_degraded_warning.id = "SENSOR_FUSION_DEGRADED";
    fusion_degraded_warning.message = "SENSOR DATA DEGRADED";
    fusion_degraded_warning.priority = WarningPriority::MEDIUM;
    fusion_degraded_warning.type = WarningType::COMBINED;
    fusion_degraded_warning.source = Subsystem::SENSOR_FUSION;
    fusion_degraded_warning.visual_color = "amber";
    fusion_degraded_warning.display_delay = std::chrono::milliseconds(500);
    fusion_degraded_warning.aural_delay = std::chrono::milliseconds(500);
    if (warning_system->registerWarning(fusion_degraded_warning) != StatusCode::OK) {
        AP_LOG_CRITICAL(Subsystem::DATA_FUSION, "Failed to register the degraded sensor crew alert");
        return 1;
    }

    WarningConfig pilot_input_degraded_warning{};
    pilot_input_degraded_warning.id = "PILOT_INPUT_DEGRADED";
    pilot_input_degraded_warning.message = "MANUAL INPUT DEGRADED";
    pilot_input_degraded_warning.priority = WarningPriority::MEDIUM;
    pilot_input_degraded_warning.type = WarningType::VISUAL;
    pilot_input_degraded_warning.source = Subsystem::FLIGHT_CONTROL;
    pilot_input_degraded_warning.visual_color = "amber";
    if (warning_system->registerWarning(pilot_input_degraded_warning) != StatusCode::OK) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "Failed to register the pilot input crew caution");
        return 1;
    }

    // Register for warnings
    warning_system->registerWarningCallback(
        [](const ActiveWarning& warning) {
            if (warning.state != WarningState::ACTIVE) return;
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

    if (!sensor_interface->checkBusSensorRedundancyCompliance()) {
        std::cerr << "Application bus sensor redundancy check failed" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Application bus sensor redundancy check failed");
        return 1;
    }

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
    const auto independent_monitors = fep->getRedundantMonitoringHandle();
    FEPMonitorWarnings monitor_warnings(*warning_system);
    if (!independent_monitors || monitor_warnings.initialize() != StatusCode::OK) {
        AP_LOG_CRITICAL(Subsystem::ENVELOPE_PROTECTION, "Failed to register independent envelope alerts");
        return 1;
    }
    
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
    if (afdm->initializeARINC653Partitioning(
            runtime_config.enable_arinc653_partitioning) != StatusCode::OK) {
        std::cerr << "Failed to initialize autopilot flight director partitioning" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to initialize autopilot flight director partitioning");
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
        !fms_bus ||
        primary_sensor_bus->initialize() != StatusCode::OK ||
        secondary_sensor_bus->initialize() != StatusCode::OK ||
        fms_bus->initialize() != StatusCode::OK ||
        arinc_sensor_adapter->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize ARINC sensor input path" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize ARINC sensor input path");
        return 1;
    }

    const bool primary_bus_simulated =
        primary_sensor_bus->usesSimulationBackend();
    const bool secondary_bus_simulated =
        secondary_sensor_bus->usesSimulationBackend();
    const bool fms_bus_simulated = fms_bus->usesSimulationBackend();
    const bool sensor_bus_modes_valid =
        primary_bus_simulated == simulation_mode &&
        secondary_bus_simulated == simulation_mode &&
        fms_bus_simulated == simulation_mode;
    StatusCode primary_bus_bit_status = StatusCode::ERROR_GENERAL;
    StatusCode secondary_bus_bit_status = StatusCode::ERROR_GENERAL;
    StatusCode fms_bus_bit_status = StatusCode::ERROR_GENERAL;
    TimePoint primary_bus_bit_checked_at{};
    TimePoint secondary_bus_bit_checked_at{};
    double primary_bus_bit_duration_ms = 0.0;
    double secondary_bus_bit_duration_ms = 0.0;
    if (sensor_bus_modes_valid) {
        const auto measure_bus_test = [](const auto& bus,
                                         StatusCode& status,
                                         TimePoint& checked_at) {
            const auto start = std::chrono::steady_clock::now();
            status = bus->runBuiltInTest();
            checked_at = std::chrono::steady_clock::now();
            return std::chrono::duration<double, std::milli>(checked_at - start).count();
        };
        primary_bus_bit_duration_ms = measure_bus_test(
            primary_sensor_bus, primary_bus_bit_status, primary_bus_bit_checked_at);
        secondary_bus_bit_duration_ms = measure_bus_test(
            secondary_sensor_bus, secondary_bus_bit_status, secondary_bus_bit_checked_at);
        TimePoint fms_bus_bit_checked_at{};
        measure_bus_test(fms_bus, fms_bus_bit_status, fms_bus_bit_checked_at);
    }
    const bool primary_bus_healthy = primary_sensor_bus->isHealthy();
    const bool secondary_bus_healthy = secondary_sensor_bus->isHealthy();
    if (!sensor_bus_modes_valid ||
        primary_bus_bit_status != StatusCode::OK ||
        secondary_bus_bit_status != StatusCode::OK ||
        fms_bus_bit_status != StatusCode::OK ||
        !primary_bus_healthy || !secondary_bus_healthy ||
        !fms_bus->isHealthy()) {
        std::cerr << "ARINC sensor bus hardware mode or health check failed" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "ARINC sensor bus hardware mode or health check failed");
        return 1;
    }

    AP_LOG_INFO(Subsystem::GENERAL,
                "Connecting configured primary and secondary sensor buses");
    if (fcc_fms_navigation->connectARINC429(fms_bus) != StatusCode::OK ||
        arinc_sensor_adapter->connectARINC429Interface(
            runtime_config.primary_sensor_bus, primary_sensor_bus) != StatusCode::OK ||
        arinc_sensor_adapter->connectARINC429Interface(
            runtime_config.secondary_sensor_bus, secondary_sensor_bus) != StatusCode::OK ||
        arinc_sensor_adapter->connectFEPMonitoring(independent_monitors) != StatusCode::OK ||
        arinc_sensor_adapter->connectSensorInterface(sensor_interface) != StatusCode::OK ||
        arinc_sensor_adapter->connectFCC(
            fcc, avionics::ARINC429SensorInputAdapter::FCCConnection::SCHEDULED_FUSION) !=
            StatusCode::OK) {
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

    if (!arinc653_health_monitor.initialize(runtime_config.healthMonitorConfig())) {
        std::cerr << "Failed to initialize ARINC 653 health monitor" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to initialize ARINC 653 health monitor");
        return 1;
    }

    // Each validated FCC instance occupies the partition with the same identifier.
    std::map<uint32_t, int> arinc653_partition_to_channel;
    for (const auto& channel : application_fcc->channels) {
        arinc653_partition_to_channel.emplace(
            static_cast<uint32_t>(channel.instance_id), channel.instance_id);
    }
    const auto health_connection = fcc->connectARINC653HealthMonitor(
        arinc653_health_monitor, arinc653_partition_to_channel);
    if (health_connection != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "ARINC 653 health monitor connection failed for " +
                         std::to_string(arinc653_partition_to_channel.size()) +
                         " FCC channels with status " +
                         std::to_string(static_cast<int>(health_connection)));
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
    
    if (arinc_sensor_adapter->startReception() != StatusCode::OK) {
        std::cerr << "Failed to start ARINC sensor input path" << std::endl;
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to start ARINC sensor input path");
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    const double application_update_rate_hz = runtime_config.fcc_update_rate_hz;
    const auto application_update_period =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / application_update_rate_hz));

    SimulationSensorSource simulation_source;
    TimePoint simulation_started{};
    double simulation_cruise_knots = 0.0;
    if (simulation_mode) {
        const auto& limits = aircraft_config.envelope_limits;
        simulation_cruise_knots =
            0.5 * (limits.min_speed_knots.soft_limit +
                   limits.max_speed_knots.soft_limit);
        simulation_started = std::chrono::steady_clock::now();
        simulation_source.running.store(true);
        try {
            simulation_source.worker = std::thread([&]() {
#if defined(__APPLE__)
                pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif
                const FlightEnvelopeCalculator envelope(aircraft_config);
                auto next_transmission = simulation_started;
                while (simulation_source.running.load()) {
                    const auto acquired = std::chrono::steady_clock::now();
                    const double seconds = std::chrono::duration<double>(
                        acquired - simulation_started).count();
                    if (transmitSimulatedCruiseSample(
                            *primary_sensor_bus, envelope, acquired, seconds,
                            simulation_cruise_knots, false) !=
                            StatusCode::OK ||
                        transmitSimulatedCruiseSample(
                            *secondary_sensor_bus, envelope, acquired, seconds,
                            simulation_cruise_knots, true) !=
                            StatusCode::OK) {
                        std::cerr << "ARINC sensor source transmission failed" << std::endl;
                        AP_LOG_ERROR(Subsystem::GENERAL, "ARINC sensor source transmission failed");
                        simulation_source.running.store(false);
                        break;
                    }
                    const auto completed = std::chrono::steady_clock::now();
                    do {
                        next_transmission += application_update_period;
                    } while (next_transmission <= completed);
                    ap::waitForPeriodicRelease(next_transmission);
                }
            });
        } catch (const std::system_error& error) {
            std::cerr << "Failed to start simulation sensor source. " << error.what() << std::endl;
            arinc_sensor_adapter->stopReception();
            fcc->disconnectARINC653HealthMonitor();
            arinc653_health_monitor.stop();
            return 1;
        }
    }

    const std::array<std::shared_ptr<avionics::ARINC429Interface>, 2>
        active_sensor_buses = {primary_sensor_bus, secondary_sensor_bus};
    const std::array<std::string, 2> fusion_source_ids = {
        runtime_config.primary_sensor_bus,
        runtime_config.secondary_sensor_bus};
    const bool sensor_input_ready =
        waitForSensorInputReady(*arinc_sensor_adapter, *sensor_interface,
                                active_sensor_buses, fusion_source_ids);
    const bool live_sensor_bus_diagnostics_recorded =
        sensor_interface->recordBusDiagnosticStatus(
            runtime_config.primary_sensor_bus,
            primary_bus_bit_status == StatusCode::OK,
            primary_sensor_bus->isHealthy(),
            primary_bus_bit_duration_ms,
            primary_bus_bit_checked_at) == StatusCode::OK &&
        sensor_interface->recordBusDiagnosticStatus(
            runtime_config.secondary_sensor_bus,
            secondary_bus_bit_status == StatusCode::OK,
            secondary_sensor_bus->isHealthy(),
            secondary_bus_bit_duration_ms,
            secondary_bus_bit_checked_at) == StatusCode::OK;
    if (!sensor_input_ready || !live_sensor_bus_diagnostics_recorded ||
        !sensor_interface->executePowerOnSelfTest().overall_pass) {
        std::cerr << "Required redundant sensor data is not ready" << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Required redundant sensor data is not ready");
        arinc_sensor_adapter->stopReception();
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    // Only the envelope task writes this cursor after startup. Each release
    // reads its own copy of a validated publication, never the live bus buffers.
    uint64_t last_envelope_sequence = 0;
    uint64_t envelope_updates = 0;
    const auto update_envelope = [fep, fep_sps_coordinator, &last_envelope_sequence,
                                  &envelope_updates](
            const AircraftStatePublication& publication, bool startup) {
        if (publication.sequence_number <= last_envelope_sequence) return StatusCode::OK;
        if (!AircraftStatePublisher::isFreshForControl(publication.state)) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        StatusCode thresholds = StatusCode::ERROR_GENERAL;
        try {
            thresholds = fep_sps_coordinator->prepareForUpdate(publication.state);
        } catch (...) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                         "Stall threshold preparation raised an exception");
        }
        if (thresholds != StatusCode::OK) {
            if (startup) return thresholds;
            // Retain independent envelope limits when SPS cannot provide
            // thresholds for this configuration.
            fep->setCoordinatedStallThresholds({});
            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                           "Using aircraft envelope limits without coordinated stall thresholds");
        }
        const auto status = fep->updateFromValidatedPublication(publication);
        if (status == StatusCode::OK) {
            last_envelope_sequence = publication.sequence_number;
            ++envelope_updates;
        }
        return status;
    };

    // Bind the FCC publication to the exact bus samples used for fusion.
    const auto publish_control_state = [&](const auto& inputs, const auto& acquisition) {
        SensorData simulated_reference;
        const SensorData* accuracy_reference = nullptr;
        if (simulation_mode) {
            TimePoint reference_timestamp{};
            for (const auto& input : inputs) {
                if (input.valid && input.sensor_data.timestamp > reference_timestamp) {
                    reference_timestamp = input.sensor_data.timestamp;
                }
            }
            if (reference_timestamp != TimePoint{} &&
                reference_timestamp >= simulation_started) {
                simulated_reference = makeSimulatedCruiseReference(
                    reference_timestamp, simulation_started,
                    simulation_cruise_knots);
                accuracy_reference = &simulated_reference;
            }
        }
        const auto status = data_fusion->updateWithIndependentSources(
            inputs, accuracy_reference);
        if (status != StatusCode::OK) {
            return status;
        }
        const auto publication = data_fusion->getLatestPublishedState();
        if (!publication) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        if (!AircraftStatePublisher::isFreshForControl(
                publication->state, publication->published_at)) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        return arinc_sensor_adapter->updateFCCWithPublishedState(*publication, acquisition);
    };
    const auto initial_acquisition = arinc_sensor_adapter->getValidatedAcquisition();
    const auto initial_fusion_inputs = collectIndependentFusionInputs(
        runtime_config, initial_acquisition);
    bool initial_fusion_inputs_fresh = initial_fusion_inputs.size() == 2;
    TimePoint initial_fusion_timestamp{};
    for (const auto& channel : initial_fusion_inputs) {
        initial_fusion_inputs_fresh = initial_fusion_inputs_fresh && channel.valid;
        if (channel.valid) {
            initial_fusion_timestamp = std::max(
                initial_fusion_timestamp, channel.sensor_data.timestamp);
        }
    }
    const StatusCode initial_fusion_status = initial_fusion_inputs_fresh
        ? publish_control_state(initial_fusion_inputs, initial_acquisition)
        : StatusCode::ERROR_TIMING_VIOLATION;
    const auto initial_publication = data_fusion->getLatestPublishedState();
    StatusCode initial_protection_status = StatusCode::ERROR_GENERAL;
    if (initial_fusion_status == StatusCode::OK && initial_publication) {
        try {
            initial_protection_status = update_envelope(*initial_publication, true);
        } catch (...) {
            AP_LOG_CRITICAL(Subsystem::ENVELOPE_PROTECTION,
                            "Envelope protection failed during startup");
        }
    }
    if (initial_protection_status != StatusCode::OK || !fcc->getPublishedAircraftState()) {
        std::cerr << "Failed to publish an initial fresh fused aircraft state"
                  << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL,
                        "Failed to publish an initial fresh fused aircraft state");
        arinc_sensor_adapter->stopReception();
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    if (!initializeApplicationRTOS(simulation_mode)) {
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
    const auto run_fusion = [&]() {
        const auto acquisition = arinc_sensor_adapter->acquireForFusion();
        const auto source_inputs = collectIndependentFusionInputs(runtime_config, acquisition);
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
        const StatusCode fusion_status =
            publish_control_state(source_inputs, acquisition);

        if (fusion_status != previous_fusion_status) {
            if (fusion_status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::GENERAL,
                             "Scheduled aircraft state fusion failed with status " +
                                 std::to_string(static_cast<int>(fusion_status)));
            }
            previous_fusion_status = fusion_status;
        }
    };
    const auto run_envelope = [data_fusion, fcc, fep, update_envelope]() {
        StatusCode status;
        if (const auto backup = fcc->getAirspeedWarningInput()) {
            status = fep->updateFromAirspeedBackup(*backup);
        } else {
            const auto publication = data_fusion->getLatestPublishedState();
            if (!publication) return;
            status = update_envelope(*publication, false);
        }
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                         "Scheduled envelope update failed with status " +
                             std::to_string(static_cast<int>(status)));
        }
    };
    const auto registration = rtos_scheduler.registerTaskFunctions(
        {{"data_fusion", run_fusion}, {"flight_envelope_protection", run_envelope}},
        initial_fusion_timestamp, data_fusion.get());
    if (registration != TaskRegistrationStatus::SUCCESS) {
        AP_LOG_CRITICAL(Subsystem::RTOS,
                        "Failed to register the fusion and envelope tasks");
        arinc_sensor_adapter->stopReception();
        stopRTOS();
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return 1;
    }

    // Stop consumers before releasing the producer and its captured input channels.
    const auto stop_control_runtime = [&]() {
        bool stopped = true;
        if (fcc->stop() != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "FCC did not stop cleanly");
            stopped = false;
        }
        if (!stopRTOS()) {
            AP_LOG_ERROR(Subsystem::RTOS, "RTOS runtime did not stop cleanly");
            stopped = false;
        }
        if (multi_fcc_architecture->stopAll() != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "FCC channels did not stop cleanly");
            stopped = false;
        }
        if (!rtos_scheduler.unregisterTaskFunctions(
                {"flight_envelope_protection", "data_fusion"}, data_fusion.get())) {
            AP_LOG_ERROR(Subsystem::RTOS, "Unable to release the fusion and envelope tasks");
            stopped = false;
        }
        simulation_source.stop();
        if (arinc_sensor_adapter->stopReception() != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, "Sensor reception did not stop cleanly");
            stopped = false;
        }
        fcc->disconnectARINC653HealthMonitor();
        arinc653_health_monitor.stop();
        return stopped;
    };

    // Starting the FCC creates the RTOS tasks for all registered callbacks.
    if (registerApplicationDirectorWithFCC(*afdm, fcc) != StatusCode::OK) {
        AP_LOG_CRITICAL(Subsystem::AUTOPILOT_DIRECTOR,
                        "Failed to register flight director tasks before RTOS startup");
        stop_control_runtime();
        return 1;
    }
    if (fcc->startWithRTOS() != StatusCode::OK || !afdm->areSchedulerTasksRunning()) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL, "Failed to start flight control and director tasks");
        stop_control_runtime();
        return 1;
    }
    if (cockpit_display_status_interface->start() != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to start cockpit display status path");
        stop_control_runtime();
        return 1;
    }

    std::cout << "All components initialized and started successfully." << std::endl;
    std::cout << "Pepe Autopilot is now running..." << std::endl;
    
    const auto application_integration_period = application_update_period;
    const double loop_period_seconds =
        std::chrono::duration<double>(application_integration_period).count();
    const auto display_started_at = std::chrono::steady_clock::now();
    // Sample the completed control release at the next acquisition boundary.
    // Keep the status reader clear of both fusion and command dispatch.
    auto next_integration_time = initial_fusion_timestamp + application_integration_period *
        (1 + (display_started_at - initial_fusion_timestamp) / application_integration_period);
    auto next_display_update_time = next_integration_time;
    auto next_status_report_time = next_integration_time;
    const auto sensor_health_update_interval =
        sensor_health_maintenance_interface->getConfig().health_update_interval;
    auto next_sensor_health_update_time =
        next_integration_time + sensor_health_update_interval;
    auto last_display_update_time = next_integration_time;
    std::uint64_t integration_cycle = 0U;
    std::uint64_t missed_envelope_updates = 0U;
    std::uint64_t missed_stall_updates = 0U;
    PilotControlInputAdapter pilot_control_input_adapter;

    int exit_status = 0;
    bool fcc_alert_active = false;
    bool stall_timing_alert = false;
    bool fusion_degraded_alert_active = false;
    bool pilot_input_alert_active = false;
    FCCControlWarning fcc_warning(next_integration_time);
    ap::waitForPeriodicRelease(next_integration_time);
    while (shutdown_requested == 0) {
        if (simulation_mode && !simulation_source.running.load() && exit_status == 0) {
            exit_status = 1;
            AP_LOG_CRITICAL(Subsystem::GENERAL,
                            "Simulation sensor source stopped unexpectedly");
        }

        const auto cycle_start_time = std::chrono::steady_clock::now();
        const bool stall_overdue = fcc->stallTaskOverdue();
        if (stall_overdue != stall_timing_alert) {
            constexpr auto mode = SPSFailureMode::SPS_TIMING_VIOLATION;
            const auto status = stall_overdue
                ? sps_failure_annunciation->reportFailure(mode, 1.0, "Stall protection task overdue")
                : sps_failure_annunciation->clearFailure(mode);
            if (status == StatusCode::OK || (!stall_overdue && status == StatusCode::NOT_FOUND)) {
                stall_timing_alert = stall_overdue;
            } else {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION, "Stall timing alert update failed");
            }
        }
        if (monitor_warnings.update(*independent_monitors, fep->hasCurrentMonitoringUpdate()) !=
            StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Independent envelope alert update failed");
        }
        if (cycle_start_time >= next_sensor_health_update_time) {
            const StatusCode health_update_status =
                sensor_health_maintenance_interface->updatePeriodicHealthStatus(sensor_interface.get());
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
        
        const auto state_snapshot = fcc->getPublishedAircraftState();
        const auto delivery = fcc->getActuatorDelivery();
        const bool safe_state_active = fcc->isInSafeState();
        if (simulation_mode) {
            // Read diagnostics outside the dispatcher so a console write cannot
            // consume a command deadline.
            FCCSafetyEvent event;
            for (uint32_t i = 0; i < FCCSafetyEventRecorder::CAPACITY &&
                 fcc->tryReadSafetyEvent(event); ++i) {
                if (event.code == FCCSafetyEventCode::INPUT_OUTPUT_LATENCY_LIMIT_EXCEEDED) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                        "Sensor age exceeded the actuator limit on cycle " +
                        std::to_string(event.cycle_id) + ", age_ms=" + std::to_string(event.value) +
                        ", limit_ms=" + std::to_string(event.auxiliary_value));
                } else if (event.code == FCCSafetyEventCode::ACTUATOR_COMMAND_FAILURE) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                        "Actuator delivery failed on cycle " + std::to_string(event.cycle_id) +
                        ", status=" + std::to_string(static_cast<int>(event.value)) +
                        ", channel=" + std::to_string(static_cast<int>(event.auxiliary_value)));
                } else if (event.code == FCCSafetyEventCode::ACTUATOR_DEADLINE_TRANSFER) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                        "Actuator deadline failed on cycle " + std::to_string(event.cycle_id) +
                        ", elapsed_ms=" + std::to_string(event.value) +
                        ", transfer_ms=" + std::to_string(event.auxiliary_value));
                } else if (event.code == FCCSafetyEventCode::PROTECTION_UPDATE_FAILURE) {
                    auto& missed = event.auxiliary_value == 2.0 ? missed_stall_updates
                                                               : missed_envelope_updates;
                    if (++missed > 3U) continue;
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                        "Protection update failed on cycle " + std::to_string(event.cycle_id) +
                        ", status=" + std::to_string(static_cast<int>(event.value)) +
                        ", source=" + std::to_string(static_cast<int>(event.auxiliary_value)));
                } else if (event.code == FCCSafetyEventCode::PROTECTION_COMMAND_REJECTED) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                        "Protection command failed on cycle " + std::to_string(event.cycle_id) +
                        ", source=" + std::to_string(static_cast<int>(event.value)));
                }
            }
        }
        const auto warning_update_time = std::chrono::steady_clock::now();
        const bool current_delivery =
            FCCControlWarning::hasCurrentDelivery(delivery, warning_update_time);
        // Keep the scheduler, crew alerts and pilot input alive during a loss of data.
        const bool control_unavailable = fcc_warning.update(
            state_snapshot.has_value(), safe_state_active, delivery,
            warning_update_time);
        if (control_unavailable != fcc_alert_active) {
            if (control_unavailable) {
                const auto safe_state_condition = fcc->getSafeStateEntryCondition();
                const auto execution_budget_overruns =
                    fcc->getExecutionBudgetOverrunCount();
                const auto elapsed_ms = [warning_update_time](TimePoint timestamp) {
                    return timestamp == TimePoint{}
                        ? -1.0
                        : std::chrono::duration<double, std::milli>(
                              warning_update_time - timestamp).count();
                };
                const double valid_remaining_ms = delivery.valid_until == TimePoint{}
                    ? -1.0
                    : std::chrono::duration<double, std::milli>(
                          delivery.valid_until - warning_update_time).count();
                const auto last_publication = data_fusion->getLatestPublishedState();
                AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                    "Fresh aircraft state or acknowledged FCC control is unavailable: published=" +
                    std::string(state_snapshot ? "true" : "false") +
                    ", safe_state=" + (safe_state_active ? "true" : "false") +
                    ", current_delivery=" + (current_delivery ? "true" : "false") +
                    ", delivery_source=" + std::to_string(static_cast<int>(delivery.source)) +
                    ", channel_mask=" + std::to_string(delivery.channel_mask) +
                    ", actuator_path_mask=" + std::to_string(delivery.actuator_path_mask) +
                    ", actuator_fault_mask=" + std::to_string(delivery.actuator_fault_mask) +
                    ", input_sequence=" + std::to_string(delivery.input_sequence) +
                    ", last_publication_age_ms=" + std::to_string(
                        last_publication
                            ? elapsed_ms(last_publication->state.oldest_contributing_sample)
                            : -1.0) +
                    ", accepted_sensor_hz=" +
                        std::to_string(arinc_sensor_adapter->getCurrentUpdateRateHz()) +
                    ", safe_state_condition=" +
                        std::to_string(static_cast<int>(safe_state_condition)) +
                    ", execution_budget_overruns=" +
                        std::to_string(execution_budget_overruns) +
                    ", sample_age_ms=" + std::to_string(elapsed_ms(delivery.sample_time)) +
                    ", command_age_ms=" + std::to_string(elapsed_ms(delivery.command_time)) +
                    ", accepted_age_ms=" + std::to_string(elapsed_ms(delivery.accepted_at)) +
                    ", valid_remaining_ms=" + std::to_string(valid_remaining_ms));
                afdm->disengageAutopilot();
            }
            const auto alert_status = control_unavailable
                ? warning_system->activateWarning(fcc_warning.id)
                : warning_system->deactivateWarning(fcc_warning.id);
            if (alert_status == StatusCode::OK) {
                fcc_alert_active = control_unavailable;
            } else {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "FCC crew alert update failed");
            }
        }

        const bool fusion_degraded = state_snapshot &&
            (state_snapshot->sensor_status.aoa_degraded ||
             state_snapshot->sensor_status.airspeed_degraded);
        if (fusion_degraded != fusion_degraded_alert_active) {
            const auto alert_status = fusion_degraded
                ? warning_system->activateWarning(fusion_degraded_warning.id)
                : warning_system->deactivateWarning(fusion_degraded_warning.id);
            if (alert_status == StatusCode::OK) {
                fusion_degraded_alert_active = fusion_degraded;
            } else {
                AP_LOG_ERROR(Subsystem::DATA_FUSION,
                             "Degraded sensor crew alert update failed");
            }
        }

        for (const ReceivedDisplayMessage& message :
             cockpit_display_driver->receiveMessages(std::chrono::milliseconds(0))) {
            const PilotControlInputUpdateStatus input_status =
                pilot_control_input_adapter.apply(message);
            if (input_status == PilotControlInputUpdateStatus::INVALID &&
                message.type == DisplayMessageType::PILOT_INPUT &&
                message.crc_valid && message.sequence_valid) {
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                               "Rejected pilot control input with invalid value or reception time");
            }
            if (input_status == PilotControlInputUpdateStatus::APPLIED) {
                if (const auto input = pilot_control_input_adapter.takeUpdate()) {
                    if (fcc->setPilotInputSample(*input) != StatusCode::OK) {
                        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "FCC pilot input update failed");
                    }
                    if (afdm->updateScheduledPilotInputSample(*input) != StatusCode::OK) {
                        AP_LOG_ERROR(Subsystem::AUTOPILOT_DIRECTOR,
                                     "Flight director pilot input update failed");
                    }
                }
            }
        }

        warning_system->update(loop_period_seconds);

        // Process incoming route and guidance changes at the application rate.
        if (state_snapshot && !control_unavailable && fms->getFMSStatus().flight_plan_active &&
            afdm->updateFMSGuidance(*state_snapshot) != StatusCode::OK) {
            AP_LOG_WARNING(Subsystem::GENERAL, "FMS guidance update failed");
        }

        const auto display_update_now = std::chrono::steady_clock::now();
        if (display_update_now >= next_display_update_time) {
            const double display_update_period_seconds =
                std::chrono::duration<double>(
                    display_update_now - last_display_update_time).count();
            cockpit_display.update(display_update_period_seconds);
            if (state_snapshot) {
                viz_manager.update(*state_snapshot, fcc->getControlCommands(), fcc.get(),
                                   fep.get(), sensor_interface.get());
            }
            last_display_update_time = display_update_now;
            const auto display_interval = runtime_config.display_status_interval;
            next_display_update_time += display_interval *
                (1 + (display_update_now - next_display_update_time) / display_interval);
        }

        // Pass override state from AFD to FCC for proper command blending
        const OverrideState override_state = afdm->getPilotOverrideTransitionState();
        fcc->setPilotOverrideState(override_state.is_active,
                                   override_state.transition_in_progress,
                                   override_state.transition_progress);

        const bool pilot_input_degraded = fcc->getPilotInputState().manual_input_degraded;
        if (pilot_input_degraded != pilot_input_alert_active) {
            const auto alert_status = pilot_input_degraded
                ? warning_system->activateWarning(pilot_input_degraded_warning.id)
                : warning_system->deactivateWarning(pilot_input_degraded_warning.id);
            if (alert_status == StatusCode::OK) {
                pilot_input_alert_active = pilot_input_degraded;
            } else {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                             "Pilot input crew caution update failed");
            }
        }

        if (state_snapshot && std::chrono::steady_clock::now() >= next_status_report_time) {
            const auto& fused_state = *state_snapshot;
            const ControlCommands commands = fcc->getControlCommands();
            std::cout << "Airspeed: " << fused_state.airspeed << " knots" << std::endl;
            std::cout << "Altitude: " << fused_state.altitude << " feet" << std::endl;
            std::cout << "AoA: " << fused_state.angle_of_attack << " degrees" << std::endl;
            if (stall_overdue) {
                std::cout << "Stall protection update unavailable" << std::endl;
            } else {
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
            }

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
        } else if (!state_snapshot && cycle_start_time >= next_status_report_time) {
            std::cout << "Aircraft state unavailable" << std::endl;
            next_status_report_time = cycle_start_time + std::chrono::seconds(5);
        }
        
        ++integration_cycle;
        next_integration_time += application_integration_period;
        const auto now = std::chrono::steady_clock::now();
        if (next_integration_time <= now) {
            next_integration_time += application_integration_period *
                (1 + (now - next_integration_time) / application_integration_period);
        }
        ap::waitForPeriodicRelease(next_integration_time);
    }

    if (simulation_mode) {
        const auto sensor_rate = arinc_sensor_adapter->getCurrentUpdateRateHz();
        std::cout << "FCC recorded " << missed_envelope_updates << " envelope and "
                  << missed_stall_updates << " stall update failures." << std::endl;
        for (const auto* task : {"data_fusion", "flight_envelope_protection", "stall_protection"}) {
            if (const auto counts = rtos_scheduler.getTaskTimingCounts(task)) {
                std::cout << task << " recorded " << counts->budget_overruns << " budget overruns and "
                          << counts->deadline_misses << " missed releases." << std::endl;
            }
        }
        std::cout << "FCC accepted " << sensor_rate
                  << " fresh sensor measurements in the final second." << std::endl;
        const auto vote = standard_sps->getAoASensorVotingResult();
        std::cout << "SPS " << (vote.voting_valid ? "accepted" : "rejected")
                  << " the AoA vote with " << vote.valid_sensor_count << " valid probes and "
                  << (vote.primary_contributed + vote.secondary_contributed)
                  << " contributing buses." << std::endl;
        const auto metrics = cockpit_display_status_interface->getMetrics();
        const auto elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - display_started_at).count();
        std::cout << "FCC transmitted " << metrics.successful_transmissions.load()
                  << " cockpit updates in " << elapsed << " seconds with "
                  << metrics.failed_transmissions.load() << " failures." << std::endl;
    }
    if (!stop_control_runtime()) {
        exit_status = 1;
    }
    if (standard_sps->getFDRIntegration()->shutdown() != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION, "Failed to finish recording stall protection telemetry");
        exit_status = 1;
    }
    if (fcc_fms_navigation->shutdown() != StatusCode::OK) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                       "FCC FMS input did not shut down cleanly");
        exit_status = 1;
    }
    if (fms_bus->shutdown() != StatusCode::OK) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                       "FMS ARINC 429 bus did not shut down cleanly");
        exit_status = 1;
    }
    if (simulation_mode) {
        const auto monitors = fcc->getCertificationManager();
        const auto performance = monitors->getPerformanceMonitor();
        if (performance->stopContinuousMonitoring() != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Unable to finish simulation measurements");
            exit_status = 1;
        }
        const auto latest = data_fusion->getLatestPublishedState();
        const auto validation = afdm->getSensorValidationStatistics();
        const auto delays = monitors->getLoopDelayValidator()->getStatistics();
        std::cout << "FCC accepted " << arinc_sensor_adapter->getComplianceStatus().total_fcc_updates
                  << " fresh sensor measurements." << std::endl;
        std::cout << "FEP processed " << envelope_updates
                  << " distinct state publications." << std::endl;
        std::ostringstream report;
        report << "Simulation recorded " << integration_cycle << " application cycles, "
               << (latest ? latest->sequence_number : 0) << " state publications, "
               << validation.successful_validations << " successful director validations, "
               << validation.failed_validations << " rejected director inputs, "
               << delays.total_measurements << " sensor to actuator samples, "
               << delays.violations << " delay violations, "
               << delays.max_delay << " ms maximum delay and "
               << performance->getLostObservationCount() << " lost observations.";
        std::cout << report.str() << std::endl;
        const auto command_stats = fcc_afdm_command_interface->getStatistics();
        std::cout << "FCC received " << command_stats.received_messages
                  << " director commands and rejected " << command_stats.rejected_messages
                  << " frames." << std::endl;
    }
    cockpit_display_driver->stop();
    cockpit_display.disconnectDisplayOutput();
    cockpit_display.disconnectMCPInputDriver();
    cockpit_display_status_interface->stop();
    cockpit_display_status_interface->shutdown();
    cockpit_display_bus->shutdown();
    cockpit_display_driver->shutdown();
    afdm_fcc_command_interface->shutdown();
    fcc_afdm_command_interface->shutdown();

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
    
    std::cout << "\nPepe Autopilot shutting down..." << std::endl;
    AP_LOG_INFO(Subsystem::GENERAL, "Pepe Autopilot shutting down");
    
    return exit_status;
}
