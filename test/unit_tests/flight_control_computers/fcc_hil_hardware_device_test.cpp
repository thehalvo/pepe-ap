#include "fcc_hil_hardware_device.h"

#include <gtest/gtest.h>

#include <cmath>
#include <memory>

namespace ap::fcc::test {
namespace {

namespace hal = autopilot::hal;
using hal::HALResult;

class FCCBenchTest : public ::testing::Test {
protected:
    void SetUp() override {
        hal::ARINC429HAL::HardwareConfig bus{};
        bus.enable_parity_check = true;
        bus.rx_buffer_size = bus.tx_buffer_size = 32;
        io.arinc429 = hal::ARINCHALFactory::create_arinc429_hal(bus);
        ASSERT_NE(io.arinc429, nullptr);
        ASSERT_EQ(io.arinc429->enable_transmitter(), HALResult::SUCCESS);
        ASSERT_EQ(io.arinc429->enable_receiver(), HALResult::SUCCESS);
        ASSERT_EQ(io.arinc429->enable_loopback_mode(), HALResult::SUCCESS);

        io.afdx = hal::create_afdx_hal("");
        ASSERT_NE(io.afdx, nullptr);
        ASSERT_TRUE(io.afdx->is_simulated());
        ASSERT_TRUE(io.afdx->initialize());
        hal::VirtualLinkConfig link;
        link.vl_id = 27;
        io.virtual_link = link.vl_id;
        ASSERT_TRUE(io.afdx->create_virtual_link(link));
        ASSERT_TRUE(io.afdx->start_network());

        io.can = hal::create_canfd_simulation_hal();
        ASSERT_NE(io.can, nullptr);
        ASSERT_EQ(io.can->initialize(), HALResult::SUCCESS);
        ASSERT_EQ(io.can->set_operating_mode(hal::CANFDOperatingMode::LOOPBACK_INTERNAL),
                  HALResult::SUCCESS);
        ASSERT_EQ(io.can->start_bus(), HALResult::SUCCESS);

        io.gpio = hal::GPIOControllerFactory::create_controller(hal::HardwarePlatform::SIMULATION);
        ASSERT_NE(io.gpio, nullptr);
        ASSERT_EQ(io.gpio->initialize(), HALResult::SUCCESS);
        hal::GPIOPinConfig pin;
        pin.direction = hal::GPIODirection::BIDIRECTIONAL;
        ASSERT_EQ(io.gpio->configure_pin(pin), HALResult::SUCCESS);
        io.drive_discrete = [gpio = io.gpio, pin](bool level, TimePoint) {
            return gpio->set_pin(pin.port, pin.pin_number, level) == HALResult::SUCCESS;
        };

        auto adc = std::make_shared<hal::ADCDriverImpl>();
        adc->setSimulationMode(true);
        hal::ADCDriverConfig config;
        config.enable_auto_calibration = false;
        config.channels.emplace_back();
        config.channels.front().enabled = true;
        ASSERT_EQ(adc->initialize(config), HALResult::SUCCESS);
        io.adc = adc;
        io.drive_voltage = [adc](double volts, TimePoint) {
            adc->injectSimulatedValue(0, static_cast<uint32_t>(
                std::lround(volts * adc->getFullScaleCount() / 5.0)));
            return true;
        };

        FCCHILTestConfig settings;
        settings.enable_logging = false;
        settings.enable_result_reporting = false;
        settings.hardware_interface_probe_count = 4;
        ASSERT_EQ(framework.initialize(settings), StatusCode::OK);
    }

    FCCHILHardwareBindings io;
    FCCHILTestFrameworkIntegration framework;
};

TEST_F(FCCBenchTest, ProbesEveryDriverAndIdentifiesSimulation) {
    RecordProperty("requirements", "VR-FCC-01 VR-FCC-03");
    io.verify_physical_fixture = [] { return true; };
    framework.registerHardwareInterfaceTestDevice(makeFCCHILHardwareDevice(io));
    const auto result = framework.runHardwareInterfaceTests();
    for (const auto& [name, reasons] : result.hardware_metrics.interface_failure_reasons) {
        for (const auto& reason : reasons) ADD_FAILURE() << name << " " << reason;
    }
    EXPECT_TRUE(result.test_passed);
    EXPECT_FALSE(result.hardware_metrics.physical_hardware);
    EXPECT_EQ(io.arinc429->get_transceiver_status().rx_message_count, 4U);
    EXPECT_EQ(io.afdx->get_vl_statistics(*io.virtual_link).frames_received, 4U);
    EXPECT_EQ(io.can->get_statistics().classic_frames_received, 4U);
    EXPECT_EQ(io.gpio->get_port_statistics(io.discrete_port).read_operations, 4U);
}

TEST_F(FCCBenchTest, DetectsBrokenLinksAndStuckInputs) {
    RecordProperty("requirements", "VR-FCC-01 VR-FCC-03 VR-FCC-04");
    ASSERT_EQ(io.arinc429->disable_loopback_mode(), HALResult::SUCCESS);
    ASSERT_TRUE(io.afdx->inject_integrity_error(*io.virtual_link, true));
    ASSERT_EQ(io.can->stop_bus(), HALResult::SUCCESS);
    io.drive_discrete = [](bool, TimePoint) { return true; };
    io.drive_voltage = [](double, TimePoint) { return true; };
    framework.registerHardwareInterfaceTestDevice(makeFCCHILHardwareDevice(io));
    const auto result = framework.runHardwareInterfaceTests();
    EXPECT_FALSE(result.test_passed);
    const auto& metrics = result.hardware_metrics;
    EXPECT_EQ(metrics.interface_failed_probe_counts.at("arinc429"), 4U);
    EXPECT_EQ(metrics.interface_failed_probe_counts.at("arinc664"), 4U);
    EXPECT_EQ(metrics.interface_failed_probe_counts.at("discrete_io"), 2U);
    EXPECT_EQ(metrics.interface_failed_probe_counts.at("analog_io"), 4U);
    EXPECT_EQ(metrics.interface_probe_counts.at("can_bus"), 0U);
    EXPECT_FALSE(metrics.interface_test_results.at("can_bus"));
}

}
}
