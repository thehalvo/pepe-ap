#include "application_fcc.h"

#include "fcc_hardware_configuration_provider.h"
#include "flight_control_computer.h"
#include "hal/platform/platform_hal.h"
#include "logger.h"
#include "watchdog_monitor.h"

#include <iostream>

namespace ap {

std::optional<ApplicationFCC> createApplicationFCC(
    const ApplicationRuntimeConfiguration& runtime_config) {
    const auto fail = [](const char* reason) {
        std::cerr << reason << std::endl;
        AP_LOG_CRITICAL(Subsystem::GENERAL, reason);
        return std::nullopt;
    };
    const bool simulation = runtime_config.hardware_mode == RuntimeHardwareMode::SIMULATION;
    auto platform = simulation
        ? std::make_shared<autopilot::hal::platform::SimulationHAL>()
        : autopilot::hal::platform::PlatformHALProviderRegistry::get();
    if (!platform) {
        return fail("No platform HAL is registered for FCC memory protection");
    }

    ApplicationFCC result;
    auto& fcc = result.computer;
    fcc = std::make_shared<FlightControlComputer>(
        runtime_config.aircraft, runtime_config.fcc_update_rate_hz);
    fcc->setWatchdogMonitor(WatchdogMonitorFactory::createSoftwareWatchdog());
    auto protection = std::make_shared<FCCMemoryProtectionController>();
    fcc->setPlatformHAL(platform);
    fcc->setMemoryProtectionController(protection);
    if (!protection->isInitialized() || !fcc->getMemoryProtectionStatus().all_regions_configured) {
        return fail("FCC memory protection initialization failed");
    }

    auto provider = simulation ? createSimulationFCCHardwareConfigurationProvider()
                               : FCCHardwareConfigurationProviderRegistry::get();
    if (!provider) {
        return fail("No physical FCC hardware provider is registered");
    }
    result.sensor_sources = {runtime_config.primary_sensor_bus, runtime_config.secondary_sensor_bus};
    if (provider->createChannels(runtime_config.aircraft, runtime_config.fcc_update_rate_hz,
                                 result.sensor_sources, result.channels) != StatusCode::SUCCESS ||
        result.channels.size() != result.sensor_sources.size()) {
        return fail("FCC hardware provider could not create two independent channels");
    }
    for (size_t index = 0; index < result.channels.size(); ++index) {
        auto& channel = result.channels[index];
        const auto& vane = index == 0 ? runtime_config.primary_aoa_sensor_id
                                      : runtime_config.secondary_aoa_sensor_id;
        if (!simulation && (vane.empty() || channel.physical_aoa_sensor_id != vane ||
            channel.sensor_source_id != result.sensor_sources[index] ||
            channel.configuration_status_format !=
                avionics::AircraftConfigurationStatusFormat::PROJECT_V1)) {
            return fail("Configured sensors do not match the board acquisition resources");
        }
        channel.externally_scheduled_control = true;
    }

    result.architecture = std::make_shared<MultiFCCHardwareArchitecture>(
        2, simulation ? FCCHardwareExecutionMode::SIMULATION : FCCHardwareExecutionMode::PHYSICAL);
    if (result.architecture->initialize(result.channels) != StatusCode::SUCCESS ||
        (!simulation && !result.architecture->isPhysicalRedundancyEstablished())) {
        return fail("Independent FCC channel initialization failed");
    }
    if (fcc->setMultiFCCHardwareArchitecture(result.architecture) != StatusCode::SUCCESS) {
        return fail("Failed to connect the FCC channel architecture");
    }
    if (!simulation) {
        std::vector<FCCPhysicalChannelConfiguration> physical_channels;
        physical_channels.reserve(result.channels.size());
        for (const auto& channel : result.channels) {
            physical_channels.push_back(channel.physical_resources);
        }
        if (fcc->setPhysicalChannelConfigurations(physical_channels) != StatusCode::SUCCESS) {
            return fail("Invalid FCC physical channel configuration");
        }
    }
    fcc->setHardwareRequiredAtStartup(!simulation);
    return result;
}

}
