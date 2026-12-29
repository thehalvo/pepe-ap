#include "fcc_board_inventory.h"

#include "application_runtime_configuration.h"
#include "fcc_board_links.h"
#include "fcc_board_startup.h"
#include "physical_channel_separation.h"

#include <cstdio>
#include <utility>

namespace ap {
namespace {

bool matchesInstallation(const FCCBoardInventory& inventory,
                         const ApplicationRuntimeConfiguration& runtime) {
    const auto& first = inventory.channels[0];
    const auto& second = inventory.channels[1];
    if (!first.processor_port || !second.processor_port ||
        first.processor_port == second.processor_port) return false;

    PhysicalChannelSeparation separation(2, ChannelSeparationRequirements{});
    for (int id = 0; id < 2; ++id) {
        const auto& channel = inventory.channels[id].hardware;
        const auto& physical = channel.physical_resources;
        if (channel.instance_id != id || physical.channel_id != id ||
            channel.control_processor || channel.actuator_manager ||
            channel.sensor_source_id != (id == 0 ? runtime.primary_sensor_bus
                                                 : runtime.secondary_sensor_bus) ||
            channel.physical_aoa_sensor_id != (id == 0 ? runtime.primary_aoa_sensor_id
                                                      : runtime.secondary_aoa_sensor_id) ||
            channel.configuration_status_format !=
                avionics::AircraftConfigurationStatusFormat::PROJECT_V1 ||
            separation.configureProcessor(id, physical.processor) != StatusCode::OK ||
            separation.configurePowerSupply(id, physical.power_supply) != StatusCode::OK ||
            separation.configurePhysicalLocation(id, physical.physical_location) != StatusCode::OK ||
            separation.configureIOBoard(id, physical.io_board) != StatusCode::OK) {
            return false;
        }
    }
    return separation.validateSeparation();
}

class NativeFCCBoardPackage final : public ProductionFCCBoardPackage {
public:
    explicit NativeFCCBoardPackage(FCCBoardDiscovery discover) : discover_(discover) {}
    ~NativeFCCBoardPackage() override { shutdown(); }

    StatusCode initialize() override {
        std::string error;
        return initializeForApplication(ApplicationRuntimeConfiguration::fromEnvironment(
            AircraftConfigurationManager::getInstance().getConfiguration()), error);
    }

    StatusCode initializeForApplication(
        const ApplicationRuntimeConfiguration& runtime, std::string& error) override {
        if (ready_) return StatusCode::ALREADY_INITIALIZED;
        error.clear();
        if (!discover_) {
            error = "FCC device discovery is unavailable";
            return StatusCode::ERROR_NOT_SUPPORTED;
        }
        if (runtime.hardware_mode != RuntimeHardwareMode::PRODUCTION ||
            runtime.fcc_update_rate_hz != 50.0 || !runtime.validate(error)) {
            if (error.empty()) error = "The physical FCC requires production mode at 50 Hz";
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        try {
            FCCBoardInventory inventory;
            const auto discovery = discover_(inventory);
            if (discovery == StatusCode::ERROR_NOT_FOUND) {
                return reject(error, "Cannot load the installed FCC driver at /usr/lib/pepe/libfcc_hal.so.1");
            }
            if (discovery == StatusCode::ERROR_NOT_SUPPORTED) {
                return reject(error, "The platform does not provide FCC driver interface version 1");
            }
            if (discovery != StatusCode::OK) {
                return reject(error, "FCC hardware discovery failed");
            }
            if (!matchesInstallation(inventory, runtime)) {
                return reject(error, "FCC wiring or channel separation does not match the installation");
            }
            if (startup_.initialize(inventory, error) != StatusCode::OK) {
                return reject(error, "FCC board initialization or diagnostics failed");
            }
            platform_ = inventory.application_platform;
            channels_.reserve(inventory.channels.size());
            for (auto& source : inventory.channels) {
                auto& channel = source.hardware;
                channel.aircraft_configuration = runtime.aircraft;
                channel.update_rate_hz = runtime.fcc_update_rate_hz;
                channel.externally_scheduled_control = true;
                channel.control_processor = createFCCBoardProcessor(channel, source.processor_port);
                if (!channel.control_processor) {
                    return reject(error, "FCC processor identification or health check failed");
                }
                channels_.push_back(std::move(channel));
            }
            if (links_.provision(channels_, &error) != StatusCode::OK) {
                return reject(error, "FCC communication resources are unavailable");
            }
            if (FCCBoardActuatorManagerFactory::validateChannelPair(
                    inventory.channels[0].actuators, inventory.channels[1].actuators,
                    runtime.aircraft) != StatusCode::OK) {
                return reject(error, "Invalid or shared FCC actuator connections");
            }
            // Only enable drivers after both boards and their wiring have been checked.
            for (size_t i = 0; i < channels_.size(); ++i) {
                if (FCCBoardActuatorManagerFactory::createVerifiedManager(
                        inventory.channels[i].actuators, runtime.aircraft,
                        channels_[i].actuator_manager) != StatusCode::OK) {
                    return reject(error, "FCC actuator connection or self test failed");
                }
            }
            const auto primary = channels_[0].actuator_manager->getHardwareIdentities();
            const auto secondary = channels_[1].actuator_manager->getHardwareIdentities();
            for (const auto& left : primary) {
                for (const auto& right : secondary) {
                    if (left.sharesResourcesWith(right)) {
                        return reject(error, "FCC channels share physical actuator resources");
                    }
                }
            }
            if (MultiFCCHardwareArchitecture::validateChannelConfigurations(
                    channels_, FCCHardwareExecutionMode::PHYSICAL) != StatusCode::OK) {
                return reject(error, "Invalid physical FCC channel configuration");
            }
            ready_ = true;
            return StatusCode::OK;
        } catch (...) {
            return reject(error, "FCC hardware discovery or setup raised an exception");
        }
    }

    void shutdown() noexcept override {
        ready_ = false;
        for (auto channel = channels_.rbegin(); channel != channels_.rend(); ++channel) {
            bool disabled = true;
            if (channel->actuator_manager) {
                try {
                    disabled = channel->actuator_manager->emergencyShutdown() == StatusCode::OK;
                } catch (...) {
                    disabled = false;
                }
            }
            if (channel->control_processor) {
                try {
                    if (channel->control_processor->shutdown() != StatusCode::OK) disabled = false;
                } catch (...) {
                    disabled = false;
                }
            }
            if (!disabled) {
                std::fprintf(stderr, "FCC channel %d failed to confirm shutdown\n", channel->instance_id);
            }
        }
        channels_.clear();
        links_.reset();
        startup_.shutdown();
        platform_.reset();
    }

    bool acceptsConfiguration(const AircraftConfiguration& aircraft, Hertz rate) const override {
        if (!ready_ || rate != channels_.front().update_rate_hz) return false;
        const auto& installed = channels_.front().aircraft_configuration;
        const auto matches = [](const ControlSurfaceParameters& a, const ControlSurfaceParameters& b) {
            return a.min_deflection_deg == b.min_deflection_deg &&
                   a.max_deflection_deg == b.max_deflection_deg &&
                   a.max_rate_deg_per_sec == b.max_rate_deg_per_sec &&
                   a.max_deflection_at_max_load_deg == b.max_deflection_at_max_load_deg &&
                   a.coefficient_deg == b.coefficient_deg;
        };
        return installed.aircraft_id == aircraft.aircraft_id && installed.type == aircraft.type &&
               matches(installed.control_surfaces.elevator, aircraft.control_surfaces.elevator) &&
               matches(installed.control_surfaces.aileron, aircraft.control_surfaces.aileron) &&
               matches(installed.control_surfaces.rudder, aircraft.control_surfaces.rudder) &&
               installed.control_surfaces.aileron_pitch_roll_coupling_deg ==
                   aircraft.control_surfaces.aileron_pitch_roll_coupling_deg;
    }

    std::shared_ptr<autopilot::hal::platform::PlatformHAL>
    getApplicationPlatformHAL() const override {
        return ready_ ? platform_ : nullptr;
    }

    StatusCode getFCCChannelResources(std::vector<FCCHardwareConfig>& channels) const override {
        if (!ready_) return StatusCode::ERROR_NOT_INITIALIZED;
        channels = channels_;
        return StatusCode::OK;
    }

private:
    StatusCode reject(std::string& error, const char* reason) {
        shutdown();
        if (error.empty()) error = reason;
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    FCCBoardDiscovery discover_;
    FCCBoardStartup startup_;
    FCCBoardLinkResources links_;
    std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_;
    std::vector<FCCHardwareConfig> channels_;
    bool ready_ = false;
};

}

std::unique_ptr<ProductionFCCBoardPackage> createProductionFCCBoardPackage(
    FCCBoardDiscovery discover) {
    return std::make_unique<NativeFCCBoardPackage>(discover);
}

}
