// ARINC 629 Hardware Drivers Unit Tests
// DO-178C DAL B Compliant Test Coverage for Production Hardware Drivers
// Requirement References: VR-FCC-01, VR-FCC-04, VR-SIF-01, VR-SIF-02

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "hal/arinc629_hardware_drivers.h"
#include "hal/platform/arinc629_platform_config.h"
#include <memory>
#include <thread>
#include <chrono>

using namespace autopilot::hal;
using namespace avionics;
using namespace testing;

class HoneywellHI6130DriverTest : public ::testing::Test {
protected:
    void SetUp() override {
        simulated_register_space_.fill(0);

        simulated_register_space_[hi6130::REG_MASTER_STATUS / 4] = hi6130::MSTAT_READY;
        simulated_register_space_[hi6130::REG_DEVICE_ID / 4] = 0x61300001;
        simulated_register_space_[hi6130::REG_FIRMWARE_VERSION / 4] = 0x01020003;
        simulated_register_space_[hi6130::REG_A629_STATUS / 4] =
            hi6130::A629STAT_TX_READY | hi6130::A629STAT_SYNC_VALID;

        base_address_ = reinterpret_cast<uintptr_t>(simulated_register_space_.data());
        driver_ = std::make_unique<HoneywellHI6130Driver>(base_address_);
    }

    void TearDown() override {
        if (driver_) {
            driver_->shutdown();
        }
    }

    ARINC629HAL::HardwareConfig createDefaultConfig() {
        ARINC629HAL::HardwareConfig config;
        config.channel_id = 0;
        config.controller_type = ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130;
        config.bus_mode = ARINC629HAL::HardwareConfig::BusMode::BASIC_PROTOCOL;
        config.terminal_address = 1;
        config.transmit_interval_us = 10;
        config.sync_interval_us = 50;
        config.enable_bus_monitor = true;
        config.base_address = base_address_;
        config.irq_number = 0;
        config.interrupt_priority = InterruptPriority::HIGH;
        return config;
    }

    std::array<uint32_t, 4096> simulated_register_space_;
    uintptr_t base_address_;
    std::unique_ptr<HoneywellHI6130Driver> driver_;
};

TEST_F(HoneywellHI6130DriverTest, InitializationSuccess) {
    auto config = createDefaultConfig();
    HALResult result = driver_->initialize(config);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(HoneywellHI6130DriverTest, InitializationAlreadyInitialized) {
    auto config = createDefaultConfig();
    driver_->initialize(config);
    HALResult result = driver_->initialize(config);
    EXPECT_EQ(result, HALResult::ERROR_ALREADY_INITIALIZED);
}

TEST_F(HoneywellHI6130DriverTest, ShutdownSuccess) {
    auto config = createDefaultConfig();
    driver_->initialize(config);
    HALResult result = driver_->shutdown();
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(HoneywellHI6130DriverTest, ShutdownNotInitialized) {
    HALResult result = driver_->shutdown();
    EXPECT_EQ(result, HALResult::ERROR_NOT_INITIALIZED);
}

TEST_F(HoneywellHI6130DriverTest, GetBusStatusAfterInit) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    auto status = driver_->get_bus_status();
    EXPECT_TRUE(status.sync_valid);
}

TEST_F(HoneywellHI6130DriverTest, StartStopTransmission) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult start_result = driver_->start_transmission();
    EXPECT_EQ(start_result, HALResult::SUCCESS);

    HALResult stop_result = driver_->stop_transmission();
    EXPECT_EQ(stop_result, HALResult::SUCCESS);
}

TEST_F(HoneywellHI6130DriverTest, SetTerminalId) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult result = driver_->set_terminal_id(42);
    EXPECT_EQ(result, HALResult::SUCCESS);

    uint8_t retrieved_id;
    result = driver_->get_terminal_id(retrieved_id);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(retrieved_id, 42);
}

TEST_F(HoneywellHI6130DriverTest, SetProtocolMode) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult result = driver_->set_protocol_mode(
        ARINC629HAL::HardwareConfig::BusMode::PERIODIC_PROTOCOL);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(HoneywellHI6130DriverTest, ConfigureTiming) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult result = driver_->configure_timing(100, 20, 25000);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(HoneywellHI6130DriverTest, GetFirmwareVersion) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    uint32_t version;
    HALResult result = driver_->get_firmware_version(version);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(version, 0x01020003);
}

TEST_F(HoneywellHI6130DriverTest, GetDeviceId) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    uint32_t device_id;
    HALResult result = driver_->get_device_id(device_id);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(device_id, 0x61300001);
}

TEST_F(HoneywellHI6130DriverTest, GetDiagnostics) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    auto diagnostics = driver_->get_diagnostics();
    EXPECT_TRUE(diagnostics.bus_healthy);
    EXPECT_EQ(diagnostics.total_messages_transmitted, 0);
    EXPECT_EQ(diagnostics.total_messages_received, 0);
}

TEST_F(HoneywellHI6130DriverTest, ClearErrorCounters) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult result = driver_->clear_error_counters();
    EXPECT_EQ(result, HALResult::SUCCESS);

    auto diagnostics = driver_->get_diagnostics();
    EXPECT_EQ(diagnostics.crc_errors, 0);
    EXPECT_EQ(diagnostics.collision_errors, 0);
}

TEST_F(HoneywellHI6130DriverTest, TransmitMessageNotInitialized) {
    ARINC629Message message;
    message.header.message_id = 0x0100;
    message.header.data_length = 4;
    message.data[0] = 0x01;
    message.data[1] = 0x02;
    message.data[2] = 0x03;
    message.data[3] = 0x04;
    message.calculateCRC();

    HALResult result = driver_->transmit_message(message);
    EXPECT_EQ(result, HALResult::ERROR_NOT_INITIALIZED);
}

TEST_F(HoneywellHI6130DriverTest, IsMessageAvailableNotInitialized) {
    bool available = driver_->is_message_available();
    EXPECT_FALSE(available);
}


class DDCBU65169DriverTest : public ::testing::Test {
protected:
    void SetUp() override {
        simulated_register_space_.fill(0);

        simulated_register_space_[bu65169::REG_GLOBAL_STATUS / 4] = 0;
        simulated_register_space_[bu65169::REG_BOARD_ID / 4] = 0x65160001;
        simulated_register_space_[bu65169::REG_FIRMWARE_VERSION / 4] = 0x02010004;
        simulated_register_space_[bu65169::REG_SERIAL_NUMBER / 4] = 0x12345678;
        simulated_register_space_[bu65169::REG_TEMPERATURE / 4] = 250;

        simulated_register_space_[(bu65169::REG_CHA_STATUS) / 4] =
            bu65169::CHSTAT_TX_READY | bu65169::CHSTAT_SYNC_VALID;
        simulated_register_space_[(bu65169::REG_CHB_STATUS) / 4] =
            bu65169::CHSTAT_TX_READY | bu65169::CHSTAT_SYNC_VALID;

        base_address_ = reinterpret_cast<uintptr_t>(simulated_register_space_.data());
        driver_ = std::make_unique<DDCBU65169Driver>(base_address_);
    }

    void TearDown() override {
        if (driver_) {
            driver_->shutdown();
        }
    }

    ARINC629HAL::HardwareConfig createDefaultConfig() {
        ARINC629HAL::HardwareConfig config;
        config.channel_id = 0;
        config.controller_type = ARINC629HAL::HardwareConfig::ControllerType::DDC_BU_65169;
        config.bus_mode = ARINC629HAL::HardwareConfig::BusMode::BASIC_PROTOCOL;
        config.terminal_address = 1;
        config.transmit_interval_us = 10;
        config.sync_interval_us = 50;
        config.enable_bus_monitor = true;
        config.base_address = base_address_;
        config.irq_number = 0;
        config.interrupt_priority = InterruptPriority::HIGH;
        return config;
    }

    std::array<uint32_t, 8192> simulated_register_space_;
    uintptr_t base_address_;
    std::unique_ptr<DDCBU65169Driver> driver_;
};

TEST_F(DDCBU65169DriverTest, InitializationSuccess) {
    auto config = createDefaultConfig();
    HALResult result = driver_->initialize(config);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(DDCBU65169DriverTest, InitializationAlreadyInitialized) {
    auto config = createDefaultConfig();
    driver_->initialize(config);
    HALResult result = driver_->initialize(config);
    EXPECT_EQ(result, HALResult::ERROR_ALREADY_INITIALIZED);
}

TEST_F(DDCBU65169DriverTest, ShutdownSuccess) {
    auto config = createDefaultConfig();
    driver_->initialize(config);
    HALResult result = driver_->shutdown();
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(DDCBU65169DriverTest, GetBusStatusAfterInit) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    auto status = driver_->get_bus_status();
    EXPECT_TRUE(status.sync_valid);
}

TEST_F(DDCBU65169DriverTest, SelectActiveChannel) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult result = driver_->select_active_channel(DDCBU65169Driver::Channel::B);
    EXPECT_EQ(result, HALResult::SUCCESS);

    DDCBU65169Driver::Channel channel;
    result = driver_->get_active_channel(channel);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(channel, DDCBU65169Driver::Channel::B);
}

TEST_F(DDCBU65169DriverTest, EnableDisableChannel) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult result = driver_->enable_channel(DDCBU65169Driver::Channel::A);
    EXPECT_EQ(result, HALResult::SUCCESS);

    result = driver_->disable_channel(DDCBU65169Driver::Channel::A);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(DDCBU65169DriverTest, EnableRedundancyMode) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult result = driver_->enable_redundancy_mode();
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_TRUE(driver_->is_redundancy_mode_active());

    result = driver_->disable_redundancy_mode();
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_FALSE(driver_->is_redundancy_mode_active());
}

TEST_F(DDCBU65169DriverTest, SetTerminalId) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult result = driver_->set_terminal_id(55);
    EXPECT_EQ(result, HALResult::SUCCESS);

    uint8_t retrieved_id;
    result = driver_->get_terminal_id(retrieved_id);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(retrieved_id, 55);
}

TEST_F(DDCBU65169DriverTest, GetFirmwareVersion) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    uint32_t version;
    HALResult result = driver_->get_firmware_version(version);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(version, 0x02010004);
}

TEST_F(DDCBU65169DriverTest, GetBoardId) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    uint32_t board_id;
    HALResult result = driver_->get_board_id(board_id);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(board_id, 0x65160001);
}

TEST_F(DDCBU65169DriverTest, GetSerialNumber) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    uint32_t serial;
    HALResult result = driver_->get_serial_number(serial);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(serial, 0x12345678);
}

TEST_F(DDCBU65169DriverTest, GetTemperature) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    float temperature;
    HALResult result = driver_->get_temperature(temperature);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_FLOAT_EQ(temperature, 25.0f);
}

TEST_F(DDCBU65169DriverTest, GetDiagnostics) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    auto diagnostics = driver_->get_diagnostics();
    EXPECT_TRUE(diagnostics.bus_healthy);
    EXPECT_EQ(diagnostics.total_messages_transmitted, 0);
}

TEST_F(DDCBU65169DriverTest, GetChannelDiagnostics) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    auto diag_a = driver_->get_channel_diagnostics(DDCBU65169Driver::Channel::A);
    auto diag_b = driver_->get_channel_diagnostics(DDCBU65169Driver::Channel::B);

    EXPECT_TRUE(diag_a.bus_healthy);
    EXPECT_TRUE(diag_b.bus_healthy);
}

TEST_F(DDCBU65169DriverTest, ConfigureMessageFilter) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult result = driver_->configure_message_filter(0x0100, true);
    EXPECT_EQ(result, HALResult::SUCCESS);

    result = driver_->configure_message_filter(0x0100, false);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(DDCBU65169DriverTest, ClearAllFilters) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult result = driver_->clear_all_filters();
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(DDCBU65169DriverTest, ConfigureTiming) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    HALResult result = driver_->configure_timing(100, 20);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(DDCBU65169DriverTest, GetBusUtilization) {
    auto config = createDefaultConfig();
    driver_->initialize(config);

    float utilization;
    HALResult result = driver_->get_bus_utilization(DDCBU65169Driver::Channel::A, utilization);
    EXPECT_EQ(result, HALResult::SUCCESS);
}


class ProductionARINC629HALFactoryTest : public ::testing::Test {
protected:
    void SetUp() override {
        simulated_hi6130_space_.fill(0);
        simulated_hi6130_space_[hi6130::REG_DEVICE_ID / 4] = 0x61300000;
        simulated_hi6130_space_[hi6130::REG_MASTER_STATUS / 4] = hi6130::MSTAT_READY;

        simulated_bu65169_space_.fill(0);
        simulated_bu65169_space_[bu65169::REG_BOARD_ID / 4] = 0x65160000;

        hi6130_base_ = reinterpret_cast<uintptr_t>(simulated_hi6130_space_.data());
        bu65169_base_ = reinterpret_cast<uintptr_t>(simulated_bu65169_space_.data());
    }

    std::array<uint32_t, 4096> simulated_hi6130_space_;
    std::array<uint32_t, 8192> simulated_bu65169_space_;
    uintptr_t hi6130_base_;
    uintptr_t bu65169_base_;
};

TEST_F(ProductionARINC629HALFactoryTest, CreateHI6130Driver) {
    ARINC629HAL::HardwareConfig config;
    config.controller_type = ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130;
    config.base_address = hi6130_base_;

    auto driver = ProductionARINC629HALFactory::create_production_arinc629_hal(config);
    EXPECT_NE(driver, nullptr);
}

TEST_F(ProductionARINC629HALFactoryTest, CreateBU65169Driver) {
    ARINC629HAL::HardwareConfig config;
    config.controller_type = ARINC629HAL::HardwareConfig::ControllerType::DDC_BU_65169;
    config.base_address = bu65169_base_;

    auto driver = ProductionARINC629HALFactory::create_production_arinc629_hal(config);
    EXPECT_NE(driver, nullptr);
}

TEST_F(ProductionARINC629HALFactoryTest, CreateCustomDriverReturnsNull) {
    ARINC629HAL::HardwareConfig config;
    config.controller_type = ARINC629HAL::HardwareConfig::ControllerType::CUSTOM;
    config.base_address = hi6130_base_;

    auto driver = ProductionARINC629HALFactory::create_production_arinc629_hal(config);
    EXPECT_EQ(driver, nullptr);
}

TEST_F(ProductionARINC629HALFactoryTest, DetectHI6130Controller) {
    ARINC629HAL::HardwareConfig::ControllerType detected;
    bool result = ProductionARINC629HALFactory::detect_controller(hi6130_base_, detected);
    EXPECT_TRUE(result);
    EXPECT_EQ(detected, ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130);
}

TEST_F(ProductionARINC629HALFactoryTest, DetectBU65169Controller) {
    ARINC629HAL::HardwareConfig::ControllerType detected;
    bool result = ProductionARINC629HALFactory::detect_controller(bu65169_base_, detected);
    EXPECT_TRUE(result);
    EXPECT_EQ(detected, ARINC629HAL::HardwareConfig::ControllerType::DDC_BU_65169);
}

TEST_F(ProductionARINC629HALFactoryTest, ValidateConfigurationSuccess) {
    ARINC629HAL::HardwareConfig config;
    config.controller_type = ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130;
    config.base_address = hi6130_base_;
    config.terminal_address = 1;

    bool result = ProductionARINC629HALFactory::validate_hardware_configuration(config);
    EXPECT_TRUE(result);
}

TEST_F(ProductionARINC629HALFactoryTest, ValidateConfigurationInvalidAddress) {
    ARINC629HAL::HardwareConfig config;
    config.controller_type = ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130;
    config.base_address = 0;
    config.terminal_address = 1;

    bool result = ProductionARINC629HALFactory::validate_hardware_configuration(config);
    EXPECT_FALSE(result);
}

TEST_F(ProductionARINC629HALFactoryTest, ValidateConfigurationInvalidTerminalId) {
    ARINC629HAL::HardwareConfig config;
    config.controller_type = ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130;
    config.base_address = hi6130_base_;
    config.terminal_address = 0;

    bool result = ProductionARINC629HALFactory::validate_hardware_configuration(config);
    EXPECT_FALSE(result);
}

TEST_F(ProductionARINC629HALFactoryTest, ValidateConfigurationTerminalIdTooHigh) {
    ARINC629HAL::HardwareConfig config;
    config.controller_type = ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130;
    config.base_address = hi6130_base_;
    config.terminal_address = 121;

    bool result = ProductionARINC629HALFactory::validate_hardware_configuration(config);
    EXPECT_FALSE(result);
}


class ARINC629MessageIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        simulated_register_space_.fill(0);
        simulated_register_space_[hi6130::REG_MASTER_STATUS / 4] = hi6130::MSTAT_READY;
        simulated_register_space_[hi6130::REG_A629_STATUS / 4] =
            hi6130::A629STAT_TX_READY | hi6130::A629STAT_SYNC_VALID;

        base_address_ = reinterpret_cast<uintptr_t>(simulated_register_space_.data());
        driver_ = std::make_unique<HoneywellHI6130Driver>(base_address_);

        ARINC629HAL::HardwareConfig config;
        config.controller_type = ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130;
        config.bus_mode = ARINC629HAL::HardwareConfig::BusMode::BASIC_PROTOCOL;
        config.terminal_address = 1;
        config.base_address = base_address_;
        driver_->initialize(config);
        driver_->start_transmission();
    }

    void TearDown() override {
        if (driver_) {
            driver_->shutdown();
        }
    }

    ARINC629Message createTestMessage(uint16_t message_id) {
        ARINC629Message message;
        message.header.message_id = message_id;
        message.header.data_length = 8;
        message.header.sequence_number = 1;
        message.data[0] = 0x01;
        message.data[1] = 0x02;
        message.data[2] = 0x03;
        message.data[3] = 0x04;
        message.data[4] = 0x05;
        message.data[5] = 0x06;
        message.data[6] = 0x07;
        message.data[7] = 0x08;
        message.calculateCRC();
        return message;
    }

    std::array<uint32_t, 4096> simulated_register_space_;
    uintptr_t base_address_;
    std::unique_ptr<HoneywellHI6130Driver> driver_;
};

TEST_F(ARINC629MessageIntegrationTest, MessageCRCValidation) {
    auto message = createTestMessage(0x0100);
    EXPECT_TRUE(message.validateCRC());

    message.data[0] = 0xFF;
    EXPECT_FALSE(message.validateCRC());
}

TEST_F(ARINC629MessageIntegrationTest, MessageSerialization) {
    auto message = createTestMessage(0x0100);
    auto serialized = message.serialize();

    EXPECT_EQ(serialized.size(), message.getTotalLength());

    EXPECT_EQ(serialized[0], 0x01);
    EXPECT_EQ(serialized[1], 0x00);
    EXPECT_EQ(serialized[2], 8);
    EXPECT_EQ(serialized[3], 1);
}

TEST_F(ARINC629MessageIntegrationTest, MessageDeserialization) {
    auto original = createTestMessage(0x0200);
    auto serialized = original.serialize();

    auto deserialized = ARINC629Message::deserialize(serialized);

    EXPECT_EQ(deserialized.header.message_id, original.header.message_id);
    EXPECT_EQ(deserialized.header.data_length, original.header.data_length);
    EXPECT_EQ(deserialized.header.sequence_number, original.header.sequence_number);
    EXPECT_TRUE(deserialized.validateCRC());
}
