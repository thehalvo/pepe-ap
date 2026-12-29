#include "production_hardware_providers.h"
#include "../hardware_provider_registry_state.h"
#include "hal/board_support_package.h"

#include <cmath>
#include <mutex>
#include <utility>

namespace ap {
namespace {

using autopilot::hal::BoardType;
using autopilot::hal::HardwarePlatform;
using autopilot::hal::platform::PlatformHAL;

StatusCode fail(std::string& error, const char* message) {
    error = message;
    return StatusCode::ERROR_HARDWARE_FAILURE;
}

bool isReadyPhysicalPlatform(const std::shared_ptr<PlatformHAL>& platform) {
    return platform && platform->is_initialized() && !platform->is_error() &&
           platform->get_platform() != HardwarePlatform::SIMULATION &&
           platform->get_board_type() != BoardType::SIMULATION_BOARD &&
           platform->get_unique_device_id() != 0;
}

bool hasPhysicalResources(const FCCHardwareConfig& channel, int id) {
    if (channel.instance_id != id ||
        channel.physical_aoa_sensor_id.empty() ||
        channel.configuration_status_format !=
            avionics::AircraftConfigurationStatusFormat::PROJECT_V1 ||
        !isReadyPhysicalPlatform(channel.platform_hal) ||
        !channel.board_support_package || !channel.control_processor ||
        !channel.control_processor->isPhysicalProcessor() ||
        !channel.control_processor->supportsVerifiedResponses() ||
        channel.physical_resources.processor.processor_id.empty() ||
        channel.control_processor->getProcessorIdentity() !=
            channel.physical_resources.processor.processor_id) {
        return false;
    }

    const auto board = channel.board_support_package->get_configuration();
    return board.board_type != BoardType::SIMULATION_BOARD &&
           !channel.expected_board_serial_number.empty() &&
           board.serial_number == channel.expected_board_serial_number &&
           channel.expected_processor_device_id != 0 &&
           channel.platform_hal->get_unique_device_id() ==
               channel.expected_processor_device_id &&
           channel.physical_resources.channel_id == id &&
           channel.physical_resources.processor.processor_type ==
               channel.processor_type &&
           channel.physical_resources.io_board.board_id == channel.io_board_id;
}

bool hasIndependentResources(const std::vector<FCCHardwareConfig>& channels) {
    if (channels.size() != 2 ||
        MultiFCCHardwareArchitecture::validateChannelConfigurations(
            channels, FCCHardwareExecutionMode::PHYSICAL) != StatusCode::OK ||
        !hasPhysicalResources(channels[0], 0) || !hasPhysicalResources(channels[1], 1)) {
        return false;
    }

    const auto& primary = channels[0];
    const auto& secondary = channels[1];
    return primary.physical_aoa_sensor_id != secondary.physical_aoa_sensor_id &&
           primary.expected_processor_device_id != secondary.expected_processor_device_id &&
           primary.expected_board_serial_number != secondary.expected_board_serial_number &&
           primary.platform_hal != secondary.platform_hal &&
           primary.board_support_package != secondary.board_support_package;
}

class ProductionFCCHardwareConfigurationProvider final
    : public FCCHardwareConfigurationProvider {
public:
    explicit ProductionFCCHardwareConfigurationProvider(
        std::unique_ptr<ProductionFCCBoardPackage> board_package)
        : board_package_(std::move(board_package)) {}

    ~ProductionFCCHardwareConfigurationProvider() override {
        board_package_->shutdown();
    }

    StatusCode initialize(std::shared_ptr<PlatformHAL>& platform, std::string& error,
                          const ApplicationRuntimeConfiguration* runtime) {
        const auto status = runtime ? board_package_->initializeForApplication(*runtime, error)
                                    : board_package_->initialize();
        if (status != StatusCode::SUCCESS) {
            if (!error.empty()) return StatusCode::ERROR_HARDWARE_FAILURE;
            return fail(error, "The linked FCC board package failed to initialize");
        }
        platform = board_package_->getApplicationPlatformHAL();
        if (!isReadyPhysicalPlatform(platform)) {
            return fail(error, "The application platform HAL is not ready on physical hardware");
        }
        if (board_package_->getFCCChannelResources(resources_) != StatusCode::SUCCESS) {
            return fail(error, "The FCC board package could not supply the channel resources");
        }
        for (auto& channel : resources_) channel.externally_scheduled_control = true;
        if (!hasIndependentResources(resources_)) {
            return fail(error, "The FCC board package contains incomplete or invalid physical resources");
        }
        return StatusCode::SUCCESS;
    }

    StatusCode createChannels(
        const AircraftConfiguration& aircraft_configuration,
        Hertz update_rate_hz,
        const std::vector<std::string>& sensor_source_ids,
        std::vector<FCCHardwareConfig>& channels) override {
        if (!std::isfinite(update_rate_hz) || update_rate_hz < 50.0 ||
            update_rate_hz > 1000.0 || sensor_source_ids.size() != resources_.size() ||
            !board_package_->acceptsConfiguration(aircraft_configuration, update_rate_hz)) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        for (size_t i = 0; i < resources_.size(); ++i) {
            if (sensor_source_ids[i] != resources_[i].sensor_source_id) {
                return StatusCode::ERROR_INVALID_PARAMETER;
            }
        }

        // Recheck the live board identities before publishing either channel.
        try {
            if (!hasIndependentResources(resources_)) return StatusCode::ERROR_HARDWARE_FAILURE;
        } catch (...) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        auto configured = resources_;
        for (auto& channel : configured) {
            channel.update_rate_hz = update_rate_hz;
            channel.aircraft_configuration = aircraft_configuration;
        }
        channels = std::move(configured);
        return StatusCode::SUCCESS;
    }

private:
    std::unique_ptr<ProductionFCCBoardPackage> board_package_;
    std::vector<FCCHardwareConfig> resources_;
};

}

StatusCode installProductionHardwareProviders(
    const ProductionFCCBoardPackageFactory& factory,
    std::string& error,
    const ApplicationRuntimeConfiguration* runtime) {
    // Serialize board initialization without holding the registry lock across driver calls.
    static std::mutex installation_mutex;
    std::lock_guard<std::mutex> installation_lock(installation_mutex);
    error.clear();

    try {
        std::shared_ptr<PlatformHAL> platform;
        {
            auto& registry = detail::hardwareProviderRegistryState();
            std::lock_guard<std::mutex> lock(registry.mutex);
            if (static_cast<bool>(registry.platform_hal) != static_cast<bool>(registry.fcc_provider)) {
                return fail(error, "Only one production hardware provider is registered");
            }
            platform = registry.platform_hal;
        }
        if (platform) {
            return isReadyPhysicalPlatform(platform) ? StatusCode::SUCCESS :
                fail(error, "The registered platform HAL is not ready on physical hardware");
        }

        auto package = factory ? factory() : nullptr;
        if (!package) {
            return fail(error, "No production FCC board package is linked");
        }
        auto provider = std::make_shared<ProductionFCCHardwareConfigurationProvider>(
            std::move(package));
        const auto status = provider->initialize(platform, error, runtime);
        if (status != StatusCode::SUCCESS) {
            return status;
        }
        if (!detail::installHardwareProviderPair(std::move(platform), std::move(provider))) {
            return fail(error, "The hardware provider registry changed during installation");
        }
        return StatusCode::SUCCESS;
    } catch (...) {
        return fail(error, "The production FCC board package raised an exception");
    }
}

}
