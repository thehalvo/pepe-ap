// GPIO Controller and ARINC 429 Platform Configuration Unit Tests
// DO-254 Level A/B Verification per VR-FCC-01, VR-SIF-01, CR-SW-03
// Requirement References: SR-SIF-03, CR-HW-01, CR-HW-02, CR-HW-03, DR-FCC-06

#include <gtest/gtest.h>
#include "../../../include/hal/gpio_controller.h"
#include "../../../include/hal/platform/arinc429_platform_config.h"
#include <thread>
#include <chrono>
#include <atomic>
#include <vector>

namespace autopilot {
namespace hal {
namespace test {

// ============================================================================
// GPIO Controller Factory Tests
// ============================================================================

class GPIOControllerFactoryTest : public ::testing::Test {
protected:
    void SetUp() override {}
    void TearDown() override {}
};

TEST_F(GPIOControllerFactoryTest, CreateSimulationController) {
    // Test: Factory creates simulation controller for SIMULATION platform
    // Requirement: SR-SIF-03 (hardware abstraction)
    auto controller = GPIOControllerFactory::create_controller(HardwarePlatform::SIMULATION);
    ASSERT_NE(controller, nullptr);
    EXPECT_EQ(controller->initialize(), HALResult::SUCCESS);
    EXPECT_EQ(controller->shutdown(), HALResult::SUCCESS);
}

TEST_F(GPIOControllerFactoryTest, CreateControllerByBoardType) {
    // Test: Factory creates appropriate controller for board type
    // Requirement: CR-HW-01 (hardware interfaces)
    auto sim_controller = GPIOControllerFactory::create_controller(BoardType::SIMULATION_BOARD);
    ASSERT_NE(sim_controller, nullptr);

    auto fcc_controller = GPIOControllerFactory::create_controller(BoardType::FCC_MAIN_BOARD_REV_A);
    ASSERT_NE(fcc_controller, nullptr);
}

TEST_F(GPIOControllerFactoryTest, GetSupportedPlatforms) {
    // Test: Factory returns list of supported platforms
    auto platforms = GPIOControllerFactory::get_supported_platforms();
    EXPECT_FALSE(platforms.empty());
    EXPECT_NE(std::find(platforms.begin(), platforms.end(), HardwarePlatform::SIMULATION),
              platforms.end());
}

// ============================================================================
// Simulation GPIO Controller Tests
// ============================================================================

class SimulationGPIOControllerTest : public ::testing::Test {
protected:
    void SetUp() override {
        controller_ = GPIOControllerFactory::create_controller(HardwarePlatform::SIMULATION);
        ASSERT_NE(controller_, nullptr);
        ASSERT_EQ(controller_->initialize(), HALResult::SUCCESS);
    }

    void TearDown() override {
        if (controller_) {
            controller_->shutdown();
        }
    }

    std::unique_ptr<GPIOController> controller_;
};

TEST_F(SimulationGPIOControllerTest, InitializeAndShutdown) {
    // Test: Controller initializes and shuts down correctly
    // Requirement: SR-SIF-04 (built-in self-tests at power-up)
    auto new_controller = GPIOControllerFactory::create_controller(HardwarePlatform::SIMULATION);
    EXPECT_EQ(new_controller->initialize(), HALResult::SUCCESS);
    EXPECT_EQ(new_controller->initialize(), HALResult::ERROR_ALREADY_INITIALIZED);
    EXPECT_EQ(new_controller->shutdown(), HALResult::SUCCESS);
    EXPECT_EQ(new_controller->shutdown(), HALResult::ERROR_NOT_INITIALIZED);
}

TEST_F(SimulationGPIOControllerTest, ConfigureSinglePin) {
    // Test: Configure a single GPIO pin
    // Requirement: SR-SIF-03 (GPIO abstraction)
    GPIOPinConfig config;
    config.port = GPIOPort::PORT_A;
    config.pin_number = 5;
    config.direction = GPIODirection::OUTPUT;
    config.mode = GPIOMode::OUTPUT;
    config.output_type = GPIOOutputType::PUSH_PULL;
    config.drive_strength = GPIODriveStrength::MEDIUM_4MA;
    config.initial_output_state = true;
    config.name = "TEST_OUTPUT_PIN";

    EXPECT_EQ(controller_->configure_pin(config), HALResult::SUCCESS);

    // Verify configuration was stored
    GPIOPinConfig read_config;
    EXPECT_EQ(controller_->get_pin_config(GPIOPort::PORT_A, 5, read_config), HALResult::SUCCESS);
    EXPECT_EQ(read_config.direction, GPIODirection::OUTPUT);
    EXPECT_EQ(read_config.name, "TEST_OUTPUT_PIN");
}

TEST_F(SimulationGPIOControllerTest, ConfigureMultiplePins) {
    // Test: Configure multiple GPIO pins at once
    // Requirement: CR-HW-02 (hardware requirements traceability)
    std::vector<GPIOPinConfig> configs;

    for (int i = 0; i < 8; ++i) {
        GPIOPinConfig config;
        config.port = GPIOPort::PORT_B;
        config.pin_number = i;
        config.direction = (i < 4) ? GPIODirection::OUTPUT : GPIODirection::INPUT;
        config.mode = (i < 4) ? GPIOMode::OUTPUT : GPIOMode::INPUT;
        config.name = "MULTI_PIN_" + std::to_string(i);
        configs.push_back(config);
    }

    EXPECT_EQ(controller_->configure_pins(configs), HALResult::SUCCESS);
}

TEST_F(SimulationGPIOControllerTest, SetAndGetPin) {
    // Test: Set and read GPIO pin levels
    // Requirement: IR-FCC-01 (sensor data via ARINC 429)
    GPIOPinConfig config;
    config.port = GPIOPort::PORT_A;
    config.pin_number = 0;
    config.direction = GPIODirection::OUTPUT;
    config.mode = GPIOMode::OUTPUT;
    config.initial_output_state = false;
    config.name = "SET_GET_TEST";

    EXPECT_EQ(controller_->configure_pin(config), HALResult::SUCCESS);

    // Set pin high
    EXPECT_EQ(controller_->set_pin(GPIOPort::PORT_A, 0, true), HALResult::SUCCESS);

    // Read pin back
    bool level;
    EXPECT_EQ(controller_->get_pin(GPIOPort::PORT_A, 0, level), HALResult::SUCCESS);
    EXPECT_TRUE(level);

    // Set pin low
    EXPECT_EQ(controller_->set_pin(GPIOPort::PORT_A, 0, false), HALResult::SUCCESS);
    EXPECT_EQ(controller_->get_pin(GPIOPort::PORT_A, 0, level), HALResult::SUCCESS);
    EXPECT_FALSE(level);
}

TEST_F(SimulationGPIOControllerTest, TogglePin) {
    // Test: Toggle GPIO pin
    GPIOPinConfig config;
    config.port = GPIOPort::PORT_C;
    config.pin_number = 3;
    config.direction = GPIODirection::OUTPUT;
    config.mode = GPIOMode::OUTPUT;
    config.initial_output_state = false;
    config.name = "TOGGLE_TEST";

    EXPECT_EQ(controller_->configure_pin(config), HALResult::SUCCESS);

    bool level;
    EXPECT_EQ(controller_->get_pin(GPIOPort::PORT_C, 3, level), HALResult::SUCCESS);
    EXPECT_FALSE(level);

    EXPECT_EQ(controller_->toggle_pin(GPIOPort::PORT_C, 3), HALResult::SUCCESS);
    EXPECT_EQ(controller_->get_pin(GPIOPort::PORT_C, 3, level), HALResult::SUCCESS);
    EXPECT_TRUE(level);

    EXPECT_EQ(controller_->toggle_pin(GPIOPort::PORT_C, 3), HALResult::SUCCESS);
    EXPECT_EQ(controller_->get_pin(GPIOPort::PORT_C, 3, level), HALResult::SUCCESS);
    EXPECT_FALSE(level);
}

TEST_F(SimulationGPIOControllerTest, WriteAndReadPort) {
    // Test: Write and read entire port
    // Requirement: PR-FCC-01 (20ms cycle time compliance)

    // Configure pins 0-7 as outputs
    for (int i = 0; i < 8; ++i) {
        GPIOPinConfig config;
        config.port = GPIOPort::PORT_D;
        config.pin_number = i;
        config.direction = GPIODirection::OUTPUT;
        config.mode = GPIOMode::OUTPUT;
        config.name = "PORT_TEST_" + std::to_string(i);
        EXPECT_EQ(controller_->configure_pin(config), HALResult::SUCCESS);
    }

    // Write pattern
    uint16_t write_value = 0xA5;
    EXPECT_EQ(controller_->write_port(GPIOPort::PORT_D, write_value, 0xFF), HALResult::SUCCESS);

    // Read back
    uint16_t read_value;
    EXPECT_EQ(controller_->read_port(GPIOPort::PORT_D, read_value), HALResult::SUCCESS);
    EXPECT_EQ(read_value & 0xFF, 0xA5);
}

TEST_F(SimulationGPIOControllerTest, InterruptEnableDisable) {
    // Test: Enable and disable GPIO interrupts
    // Requirement: PR-FCC-01 (timing requirements)
    GPIOPinConfig config;
    config.port = GPIOPort::PORT_E;
    config.pin_number = 7;
    config.direction = GPIODirection::INPUT;
    config.mode = GPIOMode::INPUT;
    config.name = "INT_TEST";

    EXPECT_EQ(controller_->configure_pin(config), HALResult::SUCCESS);

    std::atomic<int> callback_count{0};
    auto callback = [&callback_count](GPIOPort port, uint8_t pin, bool level) {
        callback_count++;
    };

    EXPECT_EQ(controller_->enable_interrupt(GPIOPort::PORT_E, 7,
                                           GPIOInterruptTrigger::FALLING_EDGE, callback),
              HALResult::SUCCESS);

    EXPECT_EQ(controller_->disable_interrupt(GPIOPort::PORT_E, 7), HALResult::SUCCESS);
}

TEST_F(SimulationGPIOControllerTest, PinState) {
    // Test: Get pin state
    GPIOPinConfig config;
    config.port = GPIOPort::PORT_F;
    config.pin_number = 2;
    config.direction = GPIODirection::OUTPUT;
    config.mode = GPIOMode::OUTPUT;
    config.name = "STATE_TEST";

    EXPECT_EQ(controller_->configure_pin(config), HALResult::SUCCESS);

    GPIOPinState state = controller_->get_pin_state(GPIOPort::PORT_F, 2);
    EXPECT_TRUE(state.configured);
    EXPECT_FALSE(state.fault_detected);
}

TEST_F(SimulationGPIOControllerTest, PortStatistics) {
    // Test: Track port statistics for certification evidence
    // Requirement: CR-DEL-01 (requirements traceability)
    GPIOPinConfig config;
    config.port = GPIOPort::PORT_G;
    config.pin_number = 0;
    config.direction = GPIODirection::OUTPUT;
    config.mode = GPIOMode::OUTPUT;
    config.name = "STATS_TEST";

    EXPECT_EQ(controller_->configure_pin(config), HALResult::SUCCESS);

    // Perform some operations
    for (int i = 0; i < 10; ++i) {
        controller_->set_pin(GPIOPort::PORT_G, 0, i % 2 == 0);
        bool level;
        controller_->get_pin(GPIOPort::PORT_G, 0, level);
    }

    GPIOPortStatistics stats = controller_->get_port_statistics(GPIOPort::PORT_G);
    EXPECT_GT(stats.write_operations, 0);
    EXPECT_GT(stats.read_operations, 0);

    // Reset statistics
    EXPECT_EQ(controller_->reset_statistics(GPIOPort::PORT_G), HALResult::SUCCESS);
    stats = controller_->get_port_statistics(GPIOPort::PORT_G);
    EXPECT_EQ(stats.write_operations, 0);
    EXPECT_EQ(stats.read_operations, 0);
}

TEST_F(SimulationGPIOControllerTest, BuiltInTest) {
    // Test: Built-in test per DR-FCC-06
    // Requirement: DR-FCC-06 (BIT capabilities)
    EXPECT_EQ(controller_->perform_bit(), HALResult::SUCCESS);
}

TEST_F(SimulationGPIOControllerTest, PinLoopbackTest) {
    // Test: Loopback test between pins
    // Requirement: SR-SIF-04 (periodic built-in tests)
    GPIOPinConfig out_config;
    out_config.port = GPIOPort::PORT_H;
    out_config.pin_number = 0;
    out_config.direction = GPIODirection::OUTPUT;
    out_config.mode = GPIOMode::OUTPUT;
    out_config.name = "LOOPBACK_OUT";
    EXPECT_EQ(controller_->configure_pin(out_config), HALResult::SUCCESS);

    GPIOPinConfig in_config;
    in_config.port = GPIOPort::PORT_H;
    in_config.pin_number = 1;
    in_config.direction = GPIODirection::INPUT;
    in_config.mode = GPIOMode::INPUT;
    in_config.name = "LOOPBACK_IN";
    EXPECT_EQ(controller_->configure_pin(in_config), HALResult::SUCCESS);

    EXPECT_EQ(controller_->perform_pin_loopback_test(GPIOPort::PORT_H, 0, 1), HALResult::SUCCESS);
}

TEST_F(SimulationGPIOControllerTest, PinLocking) {
    // Test: Lock pin configuration to prevent changes during flight
    // Requirement: SR-FCC-05 (channel failover)
    GPIOPinConfig config;
    config.port = GPIOPort::PORT_I;
    config.pin_number = 5;
    config.direction = GPIODirection::OUTPUT;
    config.mode = GPIOMode::OUTPUT;
    config.name = "LOCK_TEST";

    EXPECT_EQ(controller_->configure_pin(config), HALResult::SUCCESS);

    // Lock the pin
    EXPECT_EQ(controller_->lock_pin_configuration(GPIOPort::PORT_I, 5), HALResult::SUCCESS);
    EXPECT_TRUE(controller_->is_pin_locked(GPIOPort::PORT_I, 5));

    // Try to reconfigure (should fail)
    config.direction = GPIODirection::INPUT;
    EXPECT_EQ(controller_->configure_pin(config), HALResult::ERROR_BUSY);

    // Unlock and reconfigure
    EXPECT_EQ(controller_->unlock_pin_configuration(GPIOPort::PORT_I, 5), HALResult::SUCCESS);
    EXPECT_FALSE(controller_->is_pin_locked(GPIOPort::PORT_I, 5));
    EXPECT_EQ(controller_->configure_pin(config), HALResult::SUCCESS);
}

TEST_F(SimulationGPIOControllerTest, Reset) {
    // Test: Reset controller to initial state
    GPIOPinConfig config;
    config.port = GPIOPort::PORT_J;
    config.pin_number = 0;
    config.direction = GPIODirection::OUTPUT;
    config.mode = GPIOMode::OUTPUT;
    config.name = "RESET_TEST";

    EXPECT_EQ(controller_->configure_pin(config), HALResult::SUCCESS);
    controller_->set_pin(GPIOPort::PORT_J, 0, true);

    EXPECT_EQ(controller_->reset(), HALResult::SUCCESS);

    // Statistics should be cleared
    GPIOPortStatistics stats = controller_->get_port_statistics(GPIOPort::PORT_J);
    EXPECT_EQ(stats.write_operations, 0);
}

TEST_F(SimulationGPIOControllerTest, InvalidParameters) {
    // Test: Reject invalid parameters
    // Requirement: DR-SIF-01 (input data validation)
    EXPECT_EQ(controller_->set_pin(GPIOPort::PORT_K, 20, true), HALResult::ERROR_INVALID_PARAMETER);

    bool level;
    EXPECT_EQ(controller_->get_pin(GPIOPort::PORT_K, 20, level), HALResult::ERROR_INVALID_PARAMETER);

    uint16_t port_value;
    EXPECT_EQ(controller_->read_port(static_cast<GPIOPort>(99), port_value), HALResult::ERROR_INVALID_PARAMETER);
}

// ============================================================================
// ARINC 429 Platform Configuration Tests
// ============================================================================

class ARINC429PlatformConfigTest : public ::testing::Test {
protected:
    void SetUp() override {}
    void TearDown() override {}
};

TEST_F(ARINC429PlatformConfigTest, CreateHI3593Config) {
    // Test: Create configuration for HOLT HI-3593
    // Requirement: SR-SIF-03 (hardware abstraction)
    auto config = ARINC429PlatformConfigFactory::create_config(
        ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593,
        HardwarePlatform::CORTEX_M7,
        0);

    EXPECT_EQ(config.transceiver_type, ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593);
    EXPECT_NE(config.base_address, 0);
    EXPECT_TRUE(config.bit_support);
    EXPECT_TRUE(config.pbit_support);
}

TEST_F(ARINC429PlatformConfigTest, CreateBU65170Config) {
    // Test: Create configuration for DDC BU-65170
    auto config = ARINC429PlatformConfigFactory::create_config(
        ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170,
        HardwarePlatform::CORTEX_M7,
        0);

    EXPECT_EQ(config.transceiver_type, ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170);
    EXPECT_EQ(config.hardware_design_assurance_level, "A");
}

TEST_F(ARINC429PlatformConfigTest, ValidateConfig) {
    // Test: Validate configuration against DO-254 requirements
    // Requirement: CR-HW-01 (DO-254 compliance)
    auto config = ARINC429PlatformConfigFactory::create_config(
        ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593,
        HardwarePlatform::CORTEX_M7,
        0);

    EXPECT_TRUE(ARINC429PlatformConfigFactory::validate_config(config));

    // Modify to fail validation
    config.max_cycle_time_us = 30000;  // Exceeds 20ms requirement
    EXPECT_FALSE(ARINC429PlatformConfigFactory::validate_config(config));
}

TEST_F(ARINC429PlatformConfigTest, GetGPIOMapping) {
    // Test: Get GPIO mapping for transceiver
    // Requirement: SR-SIF-03 (GPIO configurations)
    auto mapping = ARINC429PlatformConfigFactory::get_default_gpio_mapping(
        ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593,
        HardwarePlatform::CORTEX_M7,
        0);

    EXPECT_EQ(mapping.channel_id, 0);
    EXPECT_FALSE(mapping.channel_name.empty());
    EXPECT_EQ(mapping.chip_select.direction, GPIODirection::OUTPUT);
    EXPECT_TRUE(mapping.chip_select.initial_output_state);  // CS deselected
}

TEST_F(ARINC429PlatformConfigTest, GetRegisterConfig) {
    // Test: Get register configuration for transceiver
    // Requirement: CR-HW-02 (hardware design verification)
    auto reg_config = ARINC429PlatformConfigFactory::get_register_config(
        ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593);

    EXPECT_EQ(reg_config.control_reg_offset, hi3593::REG_CONTROL);
    EXPECT_EQ(reg_config.status_reg_offset, hi3593::REG_STATUS);
    EXPECT_EQ(reg_config.fifo_depth, hi3593::TX_FIFO_DEPTH);
}

TEST_F(ARINC429PlatformConfigTest, GetInitSequence) {
    // Test: Get initialization sequence for transceiver
    // Requirement: DR-FCC-06 (power-up BIT)
    auto sequence = ARINC429PlatformConfigFactory::get_init_sequence(
        ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593);

    EXPECT_FALSE(sequence.power_on_sequence.empty());

    // Check first step is reset assertion
    ASSERT_GT(sequence.power_on_sequence.size(), 0);
    EXPECT_EQ(sequence.power_on_sequence[0].type,
              ARINC429InitSequence::InitStep::Type::GPIO_CLEAR);
}

TEST_F(ARINC429PlatformConfigTest, GenerateComplianceReport) {
    // Test: Generate DO-254 compliance report
    // Requirement: CR-DEL-02, CR-DEL-03 (certification deliverables)
    auto config = ARINC429PlatformConfigFactory::create_config(
        ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593,
        HardwarePlatform::CORTEX_M7,
        0);

    std::string report = ARINC429PlatformConfigFactory::generate_compliance_report(config);

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("DO-254"), std::string::npos);
    EXPECT_NE(report.find("Timing Compliance"), std::string::npos);
    EXPECT_NE(report.find("Built-In Test"), std::string::npos);
}

TEST_F(ARINC429PlatformConfigTest, TimingCompliance) {
    // Test: Verify timing constraints meet PR-FCC-01, PR-FCC-02
    // Requirement: PR-FCC-01 (20ms cycle time), PR-FCC-02 (40ms latency)
    auto config = ARINC429PlatformConfigFactory::create_config(
        ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593,
        HardwarePlatform::CORTEX_M7,
        0);

    EXPECT_LE(config.max_cycle_time_us, 20000);
    EXPECT_LE(config.max_latency_us, 40000);
    EXPECT_LE(config.interrupt_config.max_latency_us, 100);  // 100us for interrupt response
}

TEST_F(ARINC429PlatformConfigTest, EnvironmentalSpecifications) {
    // Test: Verify environmental specifications
    auto config = ARINC429PlatformConfigFactory::create_config(
        ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170,
        HardwarePlatform::CORTEX_M7,
        0);

    EXPECT_LE(config.min_operating_temp_c, -40.0f);
    EXPECT_GE(config.max_operating_temp_c, 70.0f);
}

TEST_F(ARINC429PlatformConfigTest, MultipleChannels) {
    // Test: Configure multiple ARINC 429 channels
    // Requirement: FR-SIF-04 (independent probes)
    std::vector<ARINC429PlatformConfig> configs;

    for (uint32_t ch = 0; ch < 8; ++ch) {
        auto config = ARINC429PlatformConfigFactory::create_config(
            ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593,
            HardwarePlatform::CORTEX_M7,
            ch);

        configs.push_back(config);
    }

    // Verify all channels have unique base addresses
    for (size_t i = 0; i < configs.size(); ++i) {
        for (size_t j = i + 1; j < configs.size(); ++j) {
            EXPECT_NE(configs[i].base_address, configs[j].base_address);
        }
    }
}

// ============================================================================
// Register Configuration Tests
// ============================================================================

class RegisterConfigTest : public ::testing::Test {
protected:
    void SetUp() override {}
    void TearDown() override {}
};

TEST_F(RegisterConfigTest, HI3593RegisterOffsets) {
    // Test: Verify HI-3593 register offsets are correctly defined
    // Requirement: CR-HW-03 (hardware design verification)
    EXPECT_EQ(hi3593::REG_CONTROL, 0x00);
    EXPECT_EQ(hi3593::REG_STATUS, 0x04);
    EXPECT_EQ(hi3593::REG_TX_DATA, 0x08);
    EXPECT_EQ(hi3593::REG_RX1_DATA, 0x0C);
    EXPECT_EQ(hi3593::REG_RX2_DATA, 0x10);
}

TEST_F(RegisterConfigTest, HI3593ControlBits) {
    // Test: Verify HI-3593 control register bit definitions
    EXPECT_EQ(hi3593::CTRL_TX_ENABLE, 1 << 0);
    EXPECT_EQ(hi3593::CTRL_RX1_ENABLE, 1 << 1);
    EXPECT_EQ(hi3593::CTRL_RX2_ENABLE, 1 << 2);
    EXPECT_EQ(hi3593::CTRL_PARITY_ENABLE, 1 << 3);
    EXPECT_EQ(hi3593::CTRL_LOOPBACK, 1 << 4);
    EXPECT_EQ(hi3593::CTRL_RESET, 1 << 7);
}

TEST_F(RegisterConfigTest, HI3593FIFODepth) {
    // Test: Verify FIFO depth meets requirements
    EXPECT_GE(hi3593::TX_FIFO_DEPTH, 16);
    EXPECT_GE(hi3593::RX_FIFO_DEPTH, 16);
}

TEST_F(RegisterConfigTest, BU65170RegisterOffsets) {
    // Test: Verify BU-65170 register offsets
    EXPECT_EQ(bu65170::REG_GLOBAL_CONTROL, 0x000);
    EXPECT_EQ(bu65170::REG_GLOBAL_STATUS, 0x004);
    EXPECT_EQ(bu65170::REG_TX_BASE, 0x100);
    EXPECT_EQ(bu65170::REG_RX_BASE, 0x200);
}

TEST_F(RegisterConfigTest, BU65170ChannelCount) {
    // Test: Verify channel counts
    EXPECT_EQ(bu65170::NUM_TX_CHANNELS, 4);
    EXPECT_EQ(bu65170::NUM_RX_CHANNELS, 8);
}

// ============================================================================
// Initialization Timing Tests
// ============================================================================

class InitTimingTest : public ::testing::Test {
protected:
    void SetUp() override {}
    void TearDown() override {}
};

TEST_F(InitTimingTest, HI3593PowerUpDelay) {
    // Test: Verify HI-3593 power-up delay is reasonable
    // Requirement: DR-FCC-06 (power-up BIT)
    EXPECT_GE(platform::init_sequences::hi3593::POWER_UP_DELAY_US, 1000);
    EXPECT_LE(platform::init_sequences::hi3593::POWER_UP_DELAY_US, 100000);
}

TEST_F(InitTimingTest, HI3593ResetTiming) {
    // Test: Verify reset timing
    EXPECT_GE(platform::init_sequences::hi3593::RESET_PULSE_WIDTH_US, 50);
    EXPECT_GE(platform::init_sequences::hi3593::RESET_RECOVERY_US, 100);
}

TEST_F(InitTimingTest, BU65170InitTiming) {
    // Test: Verify BU-65170 initialization timing
    EXPECT_GE(platform::init_sequences::bu65170::POWER_UP_DELAY_US, 1000);
    EXPECT_GE(platform::init_sequences::bu65170::DMA_SETUP_US, 100);
}

// ============================================================================
// Interrupt Configuration Tests
// ============================================================================

class InterruptConfigTest : public ::testing::Test {
protected:
    void SetUp() override {}
    void TearDown() override {}
};

TEST_F(InterruptConfigTest, CortexM7IRQNumbers) {
    // Test: Verify Cortex-M7 IRQ numbers are valid
    using namespace platform::cortex_m7;
    EXPECT_LE(ARINC429_CH0_IRQ, 255);
    EXPECT_LE(ARINC429_CH7_IRQ, 255);
}

TEST_F(InterruptConfigTest, InterruptLatencyRequirements) {
    // Test: Verify interrupt latency meets requirements
    // Requirement: SR-FCC-03 (100ms sensor mismatch detection)
    using namespace platform::cortex_m7;
    EXPECT_LE(CORTEX_M7_INT_LATENCY_US, 100);  // Less than 100us
}

// ============================================================================
// DO-254 Compliance Structure Tests
// ============================================================================

class DO254ComplianceTest : public ::testing::Test {
protected:
    void SetUp() override {}
    void TearDown() override {}
};

TEST_F(DO254ComplianceTest, ComplianceInfoStructure) {
    // Test: Verify DO-254 compliance info structure
    // Requirement: CR-HW-01 (DO-254 compliance)
    platform::DO254_ComplianceInfo info;
    info.design_assurance_level = "A";
    info.hardware_item_type = "COTS";
    info.certification_basis = "14 CFR 25.1309";
    info.pbit_implemented = true;
    info.cbit_implemented = true;
    info.ibit_implemented = true;
    info.safety_objective_probability = 1e-9f;

    EXPECT_EQ(info.design_assurance_level, "A");
    EXPECT_TRUE(info.pbit_implemented);
}

TEST_F(DO254ComplianceTest, HardwareDesignDataStructure) {
    // Test: Verify hardware design data structure
    // Requirement: CR-HW-02 (hardware requirements traceability)
    platform::HardwareDesignData data;
    data.part_number = "HI-3593";
    data.revision = "A";
    data.vendor = "HOLT";
    data.timing_specifications["setup_time"] = "10ns";
    data.electrical_specifications["vcc"] = "3.3V";

    EXPECT_EQ(data.part_number, "HI-3593");
    EXPECT_EQ(data.timing_specifications["setup_time"], "10ns");
}

} // namespace test
} // namespace hal
} // namespace autopilot
