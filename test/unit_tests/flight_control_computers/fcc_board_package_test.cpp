#include "application_runtime_configuration.h"
#include "fcc_board_inventory.h"
#include "test_utils.h"

#include <gtest/gtest.h>

#include <stdexcept>

namespace ap {
namespace {

ApplicationRuntimeConfiguration productionRuntime() {
    ApplicationRuntimeConfiguration runtime(AircraftConfiguration{});
    runtime.enable_arinc653_partitioning = true;
    runtime.primary_sensor_bus = "hi3593:0x1000";
    runtime.secondary_sensor_bus = "hi3593:0x2000";
    runtime.fms_bus = "hi3593:0x3000";
    runtime.display_status_bus = "hi3593:0x4000";
    runtime.primary_aoa_sensor_id = "LEFT";
    runtime.secondary_aoa_sensor_id = "RIGHT";
    runtime.afdx_device = "/dev/alta0";
    return runtime;
}

#ifdef AP_USE_NATIVE_FCC_BOARD
TEST(FCCBoardPackageTest, DefaultBuildLinksAnUnarmedPackage) {
    RecordProperty("requirements", "SR-FCC-01 DR-FCC-06");
    auto package = createLinkedProductionFCCBoardPackage();
    ASSERT_NE(package, nullptr);
    EXPECT_EQ(package->getApplicationPlatformHAL(), nullptr);
    std::vector<FCCHardwareConfig> channels;
    EXPECT_EQ(package->getFCCChannelResources(channels), StatusCode::ERROR_NOT_INITIALIZED);
    EXPECT_TRUE(channels.empty());
}
#endif

TEST(FCCBoardPackageTest, InvalidScheduleAndSimulationStopBeforeDiscovery) {
    RecordProperty("requirements", "FR-FCC-03 DR-FCC-04");
    auto package = createProductionFCCBoardPackage([](FCCBoardInventory&) {
        ADD_FAILURE() << "Invalid configuration reached hardware discovery";
        return StatusCode::ERROR_HARDWARE_FAILURE;
    });
    auto runtime = productionRuntime();
    std::string error;
    ASSERT_TRUE(runtime.validate(error)) << error;
    runtime.fcc_update_rate_hz = 100.0;
    EXPECT_EQ(package->initializeForApplication(runtime, error), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(error.empty());
    runtime.fcc_update_rate_hz = 50.0;
    runtime.hardware_mode = RuntimeHardwareMode::SIMULATION;
    EXPECT_EQ(package->initializeForApplication(runtime, error), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(package->acceptsConfiguration(runtime.aircraft, 50.0));
}

TEST(FCCBoardPackageTest, DiscoveryFailureCannotPublishPartialResources) {
    RecordProperty("requirements", "SR-FCC-01 SR-FCC-06 DR-FCC-06");
    const FCCBoardDiscovery cases[] = {
        [](FCCBoardInventory&) { return StatusCode::ERROR_NOT_FOUND; },
        [](FCCBoardInventory&) { return StatusCode::ERROR_NOT_SUPPORTED; },
        [](FCCBoardInventory&) { return StatusCode::ERROR_HARDWARE_FAILURE; },
        [](FCCBoardInventory& inventory) {
            inventory.application_platform = std::make_shared<autopilot::hal::platform::SimulationHAL>();
            return StatusCode::OK;
        },
        [](FCCBoardInventory&) -> StatusCode { throw std::runtime_error("Disconnected"); }
    };
    for (const auto discover : cases) {
        auto package = createProductionFCCBoardPackage(discover);
        std::vector<FCCHardwareConfig> channels(1);
        channels.front().instance_id = 42;
        std::string error;
        EXPECT_EQ(package->initializeForApplication(productionRuntime(), error),
                  StatusCode::ERROR_HARDWARE_FAILURE);
        EXPECT_FALSE(error.empty());
        EXPECT_EQ(package->getApplicationPlatformHAL(), nullptr);
        EXPECT_EQ(package->getFCCChannelResources(channels), StatusCode::ERROR_NOT_INITIALIZED);
        ASSERT_EQ(channels.size(), 1U);
        EXPECT_EQ(channels.front().instance_id, 42);
        package->shutdown();
        package->shutdown();
    }
}

TEST(FCCBoardPackageTest, ProviderInstallationPreservesTheDiscoveryError) {
    RecordProperty("requirements", "SR-FCC-01 DR-FCC-06");
    const auto runtime = productionRuntime();
    const auto factory = [] {
        return createProductionFCCBoardPackage([](FCCBoardInventory&) {
            return StatusCode::ERROR_NOT_FOUND;
        });
    };
    std::string error;
    EXPECT_EQ(installProductionHardwareProviders(factory, error, &runtime),
              StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_NE(error.find("libfcc_hal.so.1"), std::string::npos) << error;
    EXPECT_FALSE(autopilot::hal::platform::PlatformHALProviderRegistry::get());
    EXPECT_FALSE(FCCHardwareConfigurationProviderRegistry::get());
}

class UnusedProcessorPort final : public FCCBoardProcessorPort {
public:
    std::string processorIdentity() const override { return {}; }
    bool readHealth(FCCBoardHealthSample&) const noexcept override { return false; }
    StatusCode exchange(const FCCBoardRequest&, FCCBoardReply&) override {
        ADD_FAILURE() << "Invalid wiring reached a processor";
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
};

TEST(FCCBoardPackageTest, RejectsSwappedSensorBusesBeforeBoardInitialization) {
    RecordProperty("requirements", "SR-FCC-01 IR-FCC-05 DR-FCC-06");
    auto package = createProductionFCCBoardPackage([](FCCBoardInventory& inventory) {
        const auto runtime = productionRuntime();
        for (int id = 0; id < 2; ++id) {
            auto& channel = inventory.channels[id];
            channel.processor_port = std::make_shared<UnusedProcessorPort>();
            auto& board = channel.hardware;
            board.instance_id = id;
            board.physical_resources = test::TestUtils::createPhysicalChannelConfiguration(id);
            board.sensor_source_id = id ? runtime.primary_sensor_bus : runtime.secondary_sensor_bus;
            board.physical_aoa_sensor_id = id ? runtime.secondary_aoa_sensor_id : runtime.primary_aoa_sensor_id;
            board.configuration_status_format = avionics::AircraftConfigurationStatusFormat::PROJECT_V1;
        }
        return StatusCode::OK;
    });
    std::string error;
    EXPECT_EQ(package->initializeForApplication(productionRuntime(), error),
              StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_NE(error.find("wiring"), std::string::npos) << error;
}

}
}
