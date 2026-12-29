#include "application_fcc.h"

#include "autopilot_flight_director.h"
#include "fcc_hardware_configuration_provider.h"
#include "flight_control_computer.h"
#include "hal/platform/platform_hal.h"
#include "logger.h"
#include "watchdog_monitor.h"

#include <iostream>
#include <utility>

namespace ap {

std::vector<DataFusionManager::SensorChannelInput> collectIndependentFusionInputs(
    const ApplicationRuntimeConfiguration& config,
    const std::shared_ptr<const std::vector<SensorData>>& acquisition) {
    if (!acquisition || acquisition->size() != 2 ||
        config.primary_sensor_bus.empty() || config.secondary_sensor_bus.empty() ||
        config.primary_sensor_bus == config.secondary_sensor_bus) {
        return {};
    }

    // Keep each physical probe with its bus even when the survivor arrives first.
    const auto* primary = &acquisition->front();
    const auto* secondary = &acquisition->back();
    if (primary->fusion_metadata.source_id == config.secondary_sensor_bus) {
        std::swap(primary, secondary);
    }
    if (primary->fusion_metadata.source_id != config.primary_sensor_bus ||
        secondary->fusion_metadata.source_id != config.secondary_sensor_bus) {
        return {};
    }

    const auto now = std::chrono::steady_clock::now();
    std::vector<DataFusionManager::SensorChannelInput> inputs;
    inputs.reserve(2);
    const auto append = [&](const SensorData& sample, const std::string& probe_id) {
        const auto& probe = sample.state.sensor_status;
        const bool valid = sample.fusion_metadata.valid &&
            probe.aoa_primary_reading_available && probe.aoa_primary_valid &&
            probe.aoa_primary_sensor_id == probe_id &&
            AircraftStatePublisher::isFreshSensorSample(sample, now);
        inputs.push_back({sample.fusion_metadata.source_id, sample, valid, probe_id});
    };
    append(*primary, config.primary_aoa_sensor_id);
    append(*secondary, config.secondary_aoa_sensor_id);
    return inputs;
}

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

StatusCode registerApplicationDirectorWithFCC(
    AutopilotFlightDirector& director,
    const std::shared_ptr<FlightControlComputer>& fcc) {
    if (!fcc) return StatusCode::ERROR_INVALID_PARAMETER;
    const StatusCode source_status = director.setScheduledAircraftStateSource(fcc);
    if (source_status != StatusCode::OK) return source_status;
    return director.registerWithScheduler();
}

}
