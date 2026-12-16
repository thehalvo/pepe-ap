#include "fcc_hardware_configuration_provider.h"
#include "../hardware_provider_registry_state.h"
#include "control_surface_actuator_manager.h"
#include <cmath>
#include <mutex>
#include <set>

namespace ap {
namespace {

class SimulationFCCHardwareConfigurationProvider final
    : public FCCHardwareConfigurationProvider {
public:
    StatusCode createChannels(
        const AircraftConfiguration& aircraft_configuration,
        Hertz update_rate_hz,
        const std::vector<std::string>& sensor_source_ids,
        std::vector<FCCHardwareConfig>& channels) override {
        if (sensor_source_ids.size() < 2 ||
            !std::isfinite(update_rate_hz) || update_rate_hz < 50.0) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        std::set<std::string> unique_sources;
        for (const auto& source_id : sensor_source_ids) {
            if (source_id.empty() || !unique_sources.insert(source_id).second) {
                return StatusCode::ERROR_INVALID_PARAMETER;
            }
        }

        std::vector<FCCHardwareConfig> configured_channels;
        configured_channels.reserve(sensor_source_ids.size());
        for (size_t channel_id = 0; channel_id < sensor_source_ids.size(); ++channel_id) {
            FCCHardwareConfig channel;
            channel.instance_id = static_cast<int>(channel_id);
            channel.update_rate_hz = update_rate_hz;
            channel.processor_type = "SIMULATION_PROCESSOR_" +
                std::to_string(channel_id);
            channel.power_supply_id = "SIMULATION_POWER_" +
                std::to_string(channel_id);
            channel.physical_location = "SIMULATION_LOCATION_" +
                std::to_string(channel_id);
            channel.max_power_watts = 100.0;
            channel.operating_temperature_c = 85.0;
            channel.independent_power_supply = true;
            channel.independent_cooling = true;
            channel.network_interface_id = "SIMULATION_NETWORK_" +
                std::to_string(channel_id);
            channel.io_board_id = "SIMULATION_IO_" +
                std::to_string(channel_id);
            channel.sensor_source_id = sensor_source_ids[channel_id];
            channel.externally_scheduled_control = true;
            channel.aircraft_configuration = aircraft_configuration;
            channel.actuator_manager =
                ControlSurfaceActuatorManagerFactory::createRedundantConfiguration(
                    "SIMULATION_ACTUATOR_PRIMARY_" + std::to_string(channel_id),
                    "SIMULATION_ACTUATOR_SECONDARY_" + std::to_string(channel_id));
            if (!channel.actuator_manager) {
                return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
            }
            configured_channels.push_back(std::move(channel));
        }

        channels = std::move(configured_channels);
        return StatusCode::SUCCESS;
    }
};

}

StatusCode FCCHardwareConfigurationProviderRegistry::install(
    std::shared_ptr<FCCHardwareConfigurationProvider> provider) {
    if (!provider) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    auto& registry = detail::hardwareProviderRegistryState();
    std::lock_guard<std::mutex> lock(registry.mutex);
    if (registry.fcc_provider) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    registry.fcc_provider = std::move(provider);
    return StatusCode::SUCCESS;
}

std::shared_ptr<FCCHardwareConfigurationProvider>
FCCHardwareConfigurationProviderRegistry::get() {
    auto& registry = detail::hardwareProviderRegistryState();
    std::lock_guard<std::mutex> lock(registry.mutex);
    return registry.fcc_provider;
}

std::shared_ptr<FCCHardwareConfigurationProvider>
createSimulationFCCHardwareConfigurationProvider() {
    return std::make_shared<SimulationFCCHardwareConfigurationProvider>();
}

}
