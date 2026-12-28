#include "production_hardware_providers.h"

#include "control_surface_actuator_manager.h"
#include "hal/board_support_package.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

class TestPhysicalPlatformHAL final
    : public autopilot::hal::platform::SimulationHAL {
public:
    explicit TestPhysicalPlatformHAL(uint32_t device_id)
        : device_id_(device_id) {}

    autopilot::hal::HardwarePlatform get_platform() const override {
        return autopilot::hal::HardwarePlatform::CORTEX_M7;
    }

    autopilot::hal::BoardType get_board_type() const override {
        return autopilot::hal::BoardType::FCC_MAIN_BOARD_REV_A;
    }

    uint32_t get_unique_device_id() const override {
        if (identity_fault) throw std::runtime_error("Device identity unavailable");
        return device_id_;
    }

    bool identity_fault = false;

private:
    uint32_t device_id_;
};

class TestBoardSupportPackage final
    : public autopilot::hal::BoardSupportPackage {
public:
    explicit TestBoardSupportPackage(std::string serial_number) {
        configuration_.board_type = autopilot::hal::BoardType::AVIONICS_FCC;
        configuration_.serial_number = std::move(serial_number);
        configuration_.part_number = "TEST_PART";
        configuration_.manufacturer = "TEST_MANUFACTURER";
    }

    autopilot::hal::HALResult initialize() override {
        return autopilot::hal::HALResult::SUCCESS;
    }
    autopilot::hal::HALResult shutdown() override {
        return autopilot::hal::HALResult::SUCCESS;
    }
    autopilot::hal::HALResult reset() override {
        return autopilot::hal::HALResult::SUCCESS;
    }
    BoardConfiguration get_configuration() const override {
        return configuration_;
    }
    autopilot::hal::HALResult perform_power_on_self_test() override {
        return autopilot::hal::HALResult::SUCCESS;
    }
    autopilot::hal::HALResult perform_continuous_built_in_test() override {
        return autopilot::hal::HALResult::SUCCESS;
    }
    std::shared_ptr<autopilot::hal::SensorConnector> get_sensor_connector(
        uint32_t) override {
        return nullptr;
    }
    std::shared_ptr<autopilot::hal::PowerSupply> get_power_supply() override {
        return nullptr;
    }
    std::shared_ptr<autopilot::hal::TemperatureMonitor>
    get_temperature_monitor() override {
        return nullptr;
    }
    autopilot::hal::HALResult configure_redundancy(uint32_t, uint32_t) override {
        return autopilot::hal::HALResult::SUCCESS;
    }
    autopilot::hal::HALResult switch_to_backup_channel(uint32_t) override {
        return autopilot::hal::HALResult::SUCCESS;
    }
    autopilot::hal::HALResult enable_hardware_watchdog(uint32_t) override {
        return autopilot::hal::HALResult::SUCCESS;
    }
    autopilot::hal::HALResult kick_hardware_watchdog() override {
        return autopilot::hal::HALResult::SUCCESS;
    }
    autopilot::hal::HALResult disable_hardware_watchdog() override {
        return autopilot::hal::HALResult::SUCCESS;
    }
    autopilot::hal::HALResult get_unique_id(
        uint8_t* buffer, size_t size) const override {
        if (!buffer || size < 16) {
            return autopilot::hal::HALResult::ERROR_INVALID_PARAMETER;
        }
        std::fill(buffer, buffer + 16, uint8_t{1});
        return autopilot::hal::HALResult::SUCCESS;
    }
    autopilot::hal::HALResult get_boot_reason() const override {
        return autopilot::hal::HALResult::SUCCESS;
    }
    uint32_t get_reset_count() const override { return 0; }
    uint32_t get_operating_hours() const override { return 0; }

private:
    BoardConfiguration configuration_{};
};

class TestProcessor final : public ap::FCCControlProcessorHandle {
public:
    explicit TestProcessor(std::string identity)
        : identity_(std::move(identity)) {}

    ap::StatusCode initialize() override { return ap::StatusCode::SUCCESS; }
    ap::StatusCode performBuiltInTest() override { return ap::StatusCode::SUCCESS; }
    ap::StatusCode start() override { return ap::StatusCode::SUCCESS; }
    ap::StatusCode shutdown() override { return ap::StatusCode::SUCCESS; }
    ap::ControlCommands processSensorData(
        const ap::SensorData&, ap::AutopilotMode,
        const ap::FMSGuidanceTargets&, uint64_t) override {
        return {};
    }
    bool supportsVerifiedResponses() const override { return true; }
    ap::FCCControlProcessorResponse processVerifiedInput(
        const ap::SensorData&, ap::AutopilotMode,
        const ap::FMSGuidanceTargets&, uint64_t) override {
        return {};
    }
    ap::StatusCode setTargets(ap::Feet, ap::Degrees, double) override {
        return ap::StatusCode::SUCCESS;
    }
    bool isHealthy() const override { return true; }
    bool isPhysicalProcessor() const override { return true; }
    std::string getProcessorIdentity() const override { return identity_; }
    double getUtilizationPercent() const override { return 1.0; }

private:
    std::string identity_;
};

ap::FCCHardwareConfig makeChannel(int channel_id) {
    const std::string suffix = std::to_string(channel_id);
    ap::FCCHardwareConfig channel;
    channel.instance_id = channel_id;
    channel.processor_type = "TEST_PROCESSOR_TYPE_" + suffix;
    channel.power_supply_id = "TEST_POWER_" + suffix;
    channel.physical_location = "TEST_LOCATION_" + suffix;
    channel.max_power_watts = 100.0;
    channel.operating_temperature_c = 85.0;
    channel.independent_power_supply = true;
    channel.independent_cooling = true;
    channel.network_interface_id = "TEST_NETWORK_" + suffix;
    channel.cross_channel_transport = ap::CrossChannelTransport::UDP_DATAGRAM;
    channel.cross_channel_bind_address = "127.0.0.1";
    channel.cross_channel_bind_port = static_cast<uint16_t>(32000 + channel_id);
    channel.cross_channel_peer_endpoints = {
        {1 - channel_id, "127.0.0.1", static_cast<uint16_t>(32001 - channel_id), -1}};
    channel.io_board_id = "TEST_IO_" + suffix;
    channel.sensor_source_id = channel_id == 0
        ? "SENSOR_PRIMARY"
        : "SENSOR_SECONDARY";
    channel.physical_aoa_sensor_id = channel_id == 0 ? "LEFT_VANE" : "RIGHT_VANE";
    channel.configuration_status_format =
        avionics::AircraftConfigurationStatusFormat::PROJECT_V1;
    channel.externally_scheduled_control = true;
    channel.physical_resources.channel_id = channel_id;
    channel.physical_resources.processor.processor_id = "TEST_CPU_" + suffix;
    channel.physical_resources.processor.processor_type = channel.processor_type;
    channel.physical_resources.power_supply.supply_id = channel.power_supply_id;
    channel.physical_resources.physical_location.location_id =
        channel.physical_location;
    channel.physical_resources.io_board.board_id = channel.io_board_id;
    channel.control_processor =
        std::make_shared<TestProcessor>(channel.physical_resources.processor.processor_id);
    channel.board_support_package =
        std::make_shared<TestBoardSupportPackage>("TEST_BOARD_" + suffix);
    channel.actuator_manager =
        std::make_shared<ap::ControlSurfaceActuatorManager>();
    channel.platform_hal = std::make_shared<TestPhysicalPlatformHAL>(
        static_cast<uint32_t>(1000 + channel_id));
    channel.expected_processor_device_id =
        static_cast<uint32_t>(1000 + channel_id);
    channel.expected_board_serial_number = "TEST_BOARD_" + suffix;
    return channel;
}

struct FixturePackageState {
    int initialize_calls = 0;
    int shutdown_calls = 0;
    std::shared_ptr<TestPhysicalPlatformHAL> application_platform =
        std::make_shared<TestPhysicalPlatformHAL>(9000);
    std::vector<ap::FCCHardwareConfig> channels{makeChannel(0), makeChannel(1)};
};

class TestBoardPackage final : public ap::ProductionFCCBoardPackage {
public:
    explicit TestBoardPackage(std::shared_ptr<FixturePackageState> state)
        : state_(std::move(state)) {}

    ap::StatusCode initialize() override {
        ++state_->initialize_calls;
        if (state_->application_platform->initialize() !=
            autopilot::hal::HALResult::SUCCESS) {
            return ap::StatusCode::ERROR_HARDWARE_FAILURE;
        }
        for (auto& channel : state_->channels) {
            if (channel.platform_hal->initialize() !=
                autopilot::hal::HALResult::SUCCESS) {
                return ap::StatusCode::ERROR_HARDWARE_FAILURE;
            }
        }
        return ap::StatusCode::SUCCESS;
    }

    void shutdown() noexcept override {
        ++state_->shutdown_calls;
        if (state_->application_platform) {
            state_->application_platform->shutdown();
        }
        for (auto& channel : state_->channels) {
            if (channel.platform_hal) {
                channel.platform_hal->shutdown();
            }
        }
    }

    std::shared_ptr<autopilot::hal::platform::PlatformHAL>
    getApplicationPlatformHAL() const override {
        return state_->application_platform;
    }

    ap::StatusCode getFCCChannelResources(
        std::vector<ap::FCCHardwareConfig>& channels) const override {
        channels = state_->channels;
        return ap::StatusCode::SUCCESS;
    }

private:
    std::shared_ptr<FixturePackageState> state_;
};

ap::ProductionFCCBoardPackageFactory packageFactory(
    const std::shared_ptr<FixturePackageState>& state) {
    return [state] { return std::make_unique<TestBoardPackage>(state); };
}

}

TEST(ProductionHardwareProviderTest, RegistersOnlyReadyResourcesAndPreservesSensorIdentity) {
    RecordProperty("requirements", "SR-FCC-01 CR-HW-01 CR-HW-03");
    using namespace ap;
    using autopilot::hal::platform::PlatformHALProviderRegistry;

    std::string error;
    EXPECT_EQ(installProductionHardwareProviders(
                  [] { return std::unique_ptr<ProductionFCCBoardPackage>{}; },
                  error),
              StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_NE(error.find("No production FCC board package is linked"),
              std::string::npos);
    EXPECT_FALSE(PlatformHALProviderRegistry::get());
    EXPECT_FALSE(FCCHardwareConfigurationProviderRegistry::get());

    const auto check_rejected = [&](auto modify) {
        auto state = std::make_shared<FixturePackageState>();
        modify(state->channels);
        EXPECT_EQ(installProductionHardwareProviders(packageFactory(state), error),
                  StatusCode::ERROR_HARDWARE_FAILURE);
        EXPECT_NE(error.find("incomplete or invalid physical resources"), std::string::npos);
        EXPECT_EQ(state->initialize_calls, 1);
        EXPECT_EQ(state->shutdown_calls, 1);
        EXPECT_FALSE(PlatformHALProviderRegistry::get());
        EXPECT_FALSE(FCCHardwareConfigurationProviderRegistry::get());
    };
    check_rejected([](auto& channels) { channels.pop_back(); });
    check_rejected([](auto& channels) { channels[0].physical_aoa_sensor_id.clear(); });
    check_rejected([](auto& channels) {
        channels[1].physical_aoa_sensor_id = channels[0].physical_aoa_sensor_id;
    });
    check_rejected([](auto& channels) {
        channels[1].configuration_status_format =
            avionics::AircraftConfigurationStatusFormat::UNSPECIFIED;
    });
    check_rejected([](auto& channels) { channels[1].cross_channel_peer_endpoints.clear(); });
    check_rejected([](auto& channels) {
        channels[0].cross_channel_peer_endpoints.front().channel_id = 0;
    });
    check_rejected([](auto& channels) {
        channels[1].physical_resources.power_supply = channels[0].physical_resources.power_supply;
        channels[1].power_supply_id = channels[0].power_supply_id;
    });
    check_rejected([](auto& channels) { channels[1].expected_board_serial_number = "OTHER"; });
    check_rejected([](auto& channels) {
        channels[1].actuator_manager = channels[0].actuator_manager;
    });
    check_rejected([](auto& channels) {
        channels[0].platform_hal = std::make_shared<autopilot::hal::platform::SimulationHAL>();
    });

    auto valid_state = std::make_shared<FixturePackageState>();
    EXPECT_EQ(installProductionHardwareProviders(
                  packageFactory(valid_state), error),
              StatusCode::SUCCESS) << error;
    ASSERT_EQ(valid_state->initialize_calls, 1);
    EXPECT_EQ(valid_state->shutdown_calls, 0);
    ASSERT_EQ(PlatformHALProviderRegistry::get(),
              valid_state->application_platform);
    const auto provider = FCCHardwareConfigurationProviderRegistry::get();
    ASSERT_NE(provider, nullptr);

    AircraftConfiguration aircraft;
    aircraft.aircraft_id = "TEST_AIRCRAFT";
    std::vector<FCCHardwareConfig> channels(1);
    channels[0].instance_id = 77;
    EXPECT_EQ(provider->createChannels(
                  aircraft, 80.0,
                  {"SENSOR_SECONDARY", "SENSOR_PRIMARY"}, channels),
              StatusCode::ERROR_INVALID_PARAMETER);
    ASSERT_EQ(channels.size(), 1U);
    EXPECT_EQ(channels[0].instance_id, 77);

    const auto secondary = std::static_pointer_cast<TestPhysicalPlatformHAL>(
        valid_state->channels[1].platform_hal);
    secondary->identity_fault = true;
    EXPECT_EQ(provider->createChannels(
                  aircraft, 80.0,
                  {"SENSOR_PRIMARY", "SENSOR_SECONDARY"}, channels),
              StatusCode::ERROR_HARDWARE_FAILURE);
    ASSERT_EQ(channels.size(), 1U);
    EXPECT_EQ(channels[0].instance_id, 77);
    secondary->identity_fault = false;

    EXPECT_EQ(provider->createChannels(
                  aircraft, 80.0,
                  {"SENSOR_PRIMARY", "SENSOR_SECONDARY"}, channels),
              StatusCode::SUCCESS);
    ASSERT_EQ(channels.size(), 2U);
    EXPECT_EQ(channels[0].sensor_source_id, "SENSOR_PRIMARY");
    EXPECT_EQ(channels[1].sensor_source_id, "SENSOR_SECONDARY");
    EXPECT_EQ(channels[0].physical_aoa_sensor_id, "LEFT_VANE");
    EXPECT_EQ(channels[1].physical_aoa_sensor_id, "RIGHT_VANE");
    EXPECT_EQ(channels[1].configuration_status_format,
              avionics::AircraftConfigurationStatusFormat::PROJECT_V1);
    EXPECT_EQ(channels[0].update_rate_hz, 80.0);
    EXPECT_EQ(channels[0].aircraft_configuration.aircraft_id,
              "TEST_AIRCRAFT");

    EXPECT_EQ(installProductionHardwareProviders(
                  [] { return std::unique_ptr<ProductionFCCBoardPackage>{}; },
                  error),
              StatusCode::SUCCESS);
    EXPECT_EQ(valid_state->initialize_calls, 1);
}
