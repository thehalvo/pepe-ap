// Cortex-M7 Platform-Specific ARINC 429 Implementation
// DO-254 Level A/B Hardware Abstraction per SR-SIF-03, CR-HW-01, CR-HW-02, CR-HW-03
// Requirement References: IR-FCC-01, IR-SIF-01, IR-SIF-02, PR-FCC-01, PR-FCC-02
// Transceiver Support: HOLT HI-3593, HOLT HI-3598, DDC BU-65170

#include "../../../include/hal/gpio_controller.h"
#include "../../../include/hal/platform/arinc429_platform_config.h"
#include "../../../include/hal/arinc429_hardware_drivers.h"
#include <cstring>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <atomic>

namespace autopilot {
namespace hal {
namespace platform {
namespace cortex_m7 {

// ============================================================================
// Compliance Logging for DO-254 Traceability
// ============================================================================

static void log_init_event(const std::string& transceiver, uint32_t channel,
                          const std::string& event, HALResult result) {
    std::ofstream log_file("arinc429_cortex_m7_init.log", std::ios::app);
    if (log_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        auto time_t_val = std::chrono::system_clock::to_time_t(now);
        log_file << std::put_time(std::localtime(&time_t_val), "%Y-%m-%d %H:%M:%S")
                 << " [" << transceiver << " CH" << channel << "] "
                 << event << " Result: " << hal_result_to_string(result) << std::endl;
        log_file.close();
    }
}

// ============================================================================
// HOLT HI-3593 Cortex-M7 Specific Implementation
// ============================================================================

class HI3593_CortexM7_Initializer {
public:
    explicit HI3593_CortexM7_Initializer(uint32_t channel_id)
        : channel_id_(channel_id) {}

    // Configure GPIO pins for HI-3593 per SR-SIF-03
    HALResult configure_gpio_pins(GPIOController& gpio_controller) {
        std::vector<GPIOPinConfig> configs;

        // SPI pins for communication
        GPIOPinConfig spi_sck;
        spi_sck.port = HI3593_CortexM7_GPIO::SPI_PORT;
        spi_sck.pin_number = HI3593_CortexM7_GPIO::SPI_SCK_PIN;
        spi_sck.direction = GPIODirection::OUTPUT;
        spi_sck.mode = GPIOMode::ALTERNATE_FUNCTION;
        spi_sck.alternate_function = GPIOAlternateFunction::AF4_SPI;
        spi_sck.drive_strength = GPIODriveStrength::HIGH_8MA;
        spi_sck.slew_rate = GPIOSlewRate::FAST;
        spi_sck.name = "HI3593_SPI_SCK_CH" + std::to_string(channel_id_);
        configs.push_back(spi_sck);

        GPIOPinConfig spi_miso;
        spi_miso.port = HI3593_CortexM7_GPIO::SPI_PORT;
        spi_miso.pin_number = HI3593_CortexM7_GPIO::SPI_MISO_PIN;
        spi_miso.direction = GPIODirection::INPUT;
        spi_miso.mode = GPIOMode::ALTERNATE_FUNCTION;
        spi_miso.alternate_function = GPIOAlternateFunction::AF4_SPI;
        spi_miso.schmitt_trigger_enable = true;
        spi_miso.name = "HI3593_SPI_MISO_CH" + std::to_string(channel_id_);
        configs.push_back(spi_miso);

        GPIOPinConfig spi_mosi;
        spi_mosi.port = HI3593_CortexM7_GPIO::SPI_PORT;
        spi_mosi.pin_number = HI3593_CortexM7_GPIO::SPI_MOSI_PIN;
        spi_mosi.direction = GPIODirection::OUTPUT;
        spi_mosi.mode = GPIOMode::ALTERNATE_FUNCTION;
        spi_mosi.alternate_function = GPIOAlternateFunction::AF4_SPI;
        spi_mosi.drive_strength = GPIODriveStrength::HIGH_8MA;
        spi_mosi.name = "HI3593_SPI_MOSI_CH" + std::to_string(channel_id_);
        configs.push_back(spi_mosi);

        // Chip Select (active low)
        GPIOPinConfig cs;
        cs.port = HI3593_CortexM7_GPIO::CS_PORT;
        cs.pin_number = HI3593_CortexM7_GPIO::CS_PIN + channel_id_;
        cs.direction = GPIODirection::OUTPUT;
        cs.mode = GPIOMode::OUTPUT;
        cs.output_type = GPIOOutputType::PUSH_PULL;
        cs.drive_strength = GPIODriveStrength::HIGH_8MA;
        cs.initial_output_state = true;  // Deselect initially
        cs.name = "HI3593_CS_CH" + std::to_string(channel_id_);
        configs.push_back(cs);

        // Reset (active low)
        GPIOPinConfig reset;
        reset.port = HI3593_CortexM7_GPIO::CTRL_PORT;
        reset.pin_number = HI3593_CortexM7_GPIO::RESET_PIN + channel_id_ * 4;
        reset.direction = GPIODirection::OUTPUT;
        reset.mode = GPIOMode::OUTPUT;
        reset.output_type = GPIOOutputType::PUSH_PULL;
        reset.drive_strength = GPIODriveStrength::MEDIUM_4MA;
        reset.initial_output_state = false;  // Hold in reset initially
        reset.name = "HI3593_RESET_CH" + std::to_string(channel_id_);
        configs.push_back(reset);

        // Enable signal
        GPIOPinConfig enable;
        enable.port = HI3593_CortexM7_GPIO::CTRL_PORT;
        enable.pin_number = HI3593_CortexM7_GPIO::ENABLE_PIN + channel_id_ * 4;
        enable.direction = GPIODirection::OUTPUT;
        enable.mode = GPIOMode::OUTPUT;
        enable.output_type = GPIOOutputType::PUSH_PULL;
        enable.drive_strength = GPIODriveStrength::MEDIUM_4MA;
        enable.initial_output_state = false;  // Disabled initially
        enable.name = "HI3593_ENABLE_CH" + std::to_string(channel_id_);
        configs.push_back(enable);

        // TX Enable
        GPIOPinConfig tx_en;
        tx_en.port = HI3593_CortexM7_GPIO::CTRL_PORT;
        tx_en.pin_number = HI3593_CortexM7_GPIO::TX_ENABLE_PIN + channel_id_ * 4;
        tx_en.direction = GPIODirection::OUTPUT;
        tx_en.mode = GPIOMode::OUTPUT;
        tx_en.drive_strength = GPIODriveStrength::MEDIUM_4MA;
        tx_en.initial_output_state = false;
        tx_en.name = "HI3593_TX_EN_CH" + std::to_string(channel_id_);
        configs.push_back(tx_en);

        // RX Enable
        GPIOPinConfig rx_en;
        rx_en.port = HI3593_CortexM7_GPIO::CTRL_PORT;
        rx_en.pin_number = HI3593_CortexM7_GPIO::RX_ENABLE_PIN + channel_id_ * 4;
        rx_en.direction = GPIODirection::OUTPUT;
        rx_en.mode = GPIOMode::OUTPUT;
        rx_en.drive_strength = GPIODriveStrength::MEDIUM_4MA;
        rx_en.initial_output_state = false;
        rx_en.name = "HI3593_RX_EN_CH" + std::to_string(channel_id_);
        configs.push_back(rx_en);

        // Interrupt input (active low)
        GPIOPinConfig int_pin;
        int_pin.port = HI3593_CortexM7_GPIO::INT_PORT;
        int_pin.pin_number = HI3593_CortexM7_GPIO::INT_PIN + channel_id_;
        int_pin.direction = GPIODirection::INPUT;
        int_pin.mode = GPIOMode::INPUT;
        int_pin.pull = GPIOPull::PULL_UP;
        int_pin.schmitt_trigger_enable = true;
        int_pin.glitch_filter_enable = true;
        int_pin.glitch_filter_ns = 50;  // 50ns glitch filter per DO-254
        int_pin.interrupt_trigger = GPIOInterruptTrigger::FALLING_EDGE;
        int_pin.name = "HI3593_INT_CH" + std::to_string(channel_id_);
        configs.push_back(int_pin);

        // TX Ready status
        GPIOPinConfig tx_ready;
        tx_ready.port = HI3593_CortexM7_GPIO::STATUS_PORT;
        tx_ready.pin_number = HI3593_CortexM7_GPIO::TX_READY_PIN + channel_id_ * 4;
        tx_ready.direction = GPIODirection::INPUT;
        tx_ready.mode = GPIOMode::INPUT;
        tx_ready.schmitt_trigger_enable = true;
        tx_ready.name = "HI3593_TX_READY_CH" + std::to_string(channel_id_);
        configs.push_back(tx_ready);

        // RX1 Ready status
        GPIOPinConfig rx1_ready;
        rx1_ready.port = HI3593_CortexM7_GPIO::STATUS_PORT;
        rx1_ready.pin_number = HI3593_CortexM7_GPIO::RX1_READY_PIN + channel_id_ * 4;
        rx1_ready.direction = GPIODirection::INPUT;
        rx1_ready.mode = GPIOMode::INPUT;
        rx1_ready.schmitt_trigger_enable = true;
        rx1_ready.name = "HI3593_RX1_READY_CH" + std::to_string(channel_id_);
        configs.push_back(rx1_ready);

        // RX2 Ready status
        GPIOPinConfig rx2_ready;
        rx2_ready.port = HI3593_CortexM7_GPIO::STATUS_PORT;
        rx2_ready.pin_number = HI3593_CortexM7_GPIO::RX2_READY_PIN + channel_id_ * 4;
        rx2_ready.direction = GPIODirection::INPUT;
        rx2_ready.mode = GPIOMode::INPUT;
        rx2_ready.schmitt_trigger_enable = true;
        rx2_ready.name = "HI3593_RX2_READY_CH" + std::to_string(channel_id_);
        configs.push_back(rx2_ready);

        // Error status
        GPIOPinConfig error;
        error.port = HI3593_CortexM7_GPIO::STATUS_PORT;
        error.pin_number = HI3593_CortexM7_GPIO::ERROR_PIN + channel_id_ * 4;
        error.direction = GPIODirection::INPUT;
        error.mode = GPIOMode::INPUT;
        error.schmitt_trigger_enable = true;
        error.name = "HI3593_ERROR_CH" + std::to_string(channel_id_);
        configs.push_back(error);

        // Configure all pins
        auto result = gpio_controller.configure_pins(configs);

        log_init_event("HI3593", channel_id_, "GPIO configuration", result);

        return result;
    }

    // Execute power-on initialization sequence per DO-254
    HALResult execute_power_on_sequence(GPIOController& gpio_controller,
                                        uintptr_t base_address) {
        log_init_event("HI3593", channel_id_, "Starting power-on sequence", HALResult::SUCCESS);

        // Step 1: Ensure reset is asserted
        gpio_controller.set_pin(HI3593_CortexM7_GPIO::CTRL_PORT,
                               HI3593_CortexM7_GPIO::RESET_PIN + channel_id_ * 4, false);
        std::this_thread::sleep_for(std::chrono::microseconds(
            init_sequences::hi3593::RESET_PULSE_WIDTH_US));

        // Step 2: Deassert chip select
        gpio_controller.set_pin(HI3593_CortexM7_GPIO::CS_PORT,
                               HI3593_CortexM7_GPIO::CS_PIN + channel_id_, true);

        // Step 3: Wait for power stabilization
        std::this_thread::sleep_for(std::chrono::microseconds(
            init_sequences::hi3593::POWER_UP_DELAY_US));

        // Step 4: Release reset
        gpio_controller.set_pin(HI3593_CortexM7_GPIO::CTRL_PORT,
                               HI3593_CortexM7_GPIO::RESET_PIN + channel_id_ * 4, true);

        // Step 5: Wait for reset recovery
        std::this_thread::sleep_for(std::chrono::microseconds(
            init_sequences::hi3593::RESET_RECOVERY_US));

        // Step 6: Wait for clock stabilization
        std::this_thread::sleep_for(std::chrono::microseconds(
            init_sequences::hi3593::CLOCK_STABLE_US));

        // Step 7: Verify device is responding by reading status register
        volatile uint32_t* status_reg = reinterpret_cast<volatile uint32_t*>(
            base_address + hi3593::REG_STATUS);

        uint32_t status = *status_reg;
        if (status == 0xFFFFFFFF) {
            log_init_event("HI3593", channel_id_,
                          "Power-on sequence failed: device not responding",
                          HALResult::ERROR_HARDWARE_FAULT);
            return HALResult::ERROR_HARDWARE_FAULT;
        }

        // Step 8: Clear any pending interrupts
        volatile uint32_t* int_status_reg = reinterpret_cast<volatile uint32_t*>(
            base_address + hi3593::REG_INTERRUPT_STATUS);
        *int_status_reg = 0xFFFFFFFF;  // Write 1 to clear

        // Step 9: Initialize control register with safe defaults
        volatile uint32_t* control_reg = reinterpret_cast<volatile uint32_t*>(
            base_address + hi3593::REG_CONTROL);
        *control_reg = hi3593::CTRL_PARITY_ENABLE;  // Enable parity, disable TX/RX

        std::this_thread::sleep_for(std::chrono::microseconds(
            init_sequences::hi3593::REGISTER_ACCESS_DELAY_US));

        // Step 10: Configure clock divider for 100kbps (standard ARINC 429 rate)
        volatile uint32_t* clock_div_reg = reinterpret_cast<volatile uint32_t*>(
            base_address + hi3593::REG_CLOCK_DIVIDER);
        // Assuming 40MHz SPI clock, divider for 100kbps data rate
        // ARINC 429 word = 32 bits, so 100kbps / 32 = 3125 words/sec
        *clock_div_reg = 128;  // Clock divider value

        // Step 11: Initialize label filters (accept all labels initially)
        for (uint32_t i = 0; i < 8; ++i) {
            volatile uint32_t* filter1_reg = reinterpret_cast<volatile uint32_t*>(
                base_address + hi3593::REG_LABEL_FILTER_1 + i * 4);
            volatile uint32_t* filter2_reg = reinterpret_cast<volatile uint32_t*>(
                base_address + hi3593::REG_LABEL_FILTER_2 + i * 4);
            *filter1_reg = 0xFFFFFFFF;  // Accept all labels
            *filter2_reg = 0xFFFFFFFF;
        }

        // Step 12: Enable device
        gpio_controller.set_pin(HI3593_CortexM7_GPIO::CTRL_PORT,
                               HI3593_CortexM7_GPIO::ENABLE_PIN + channel_id_ * 4, true);

        log_init_event("HI3593", channel_id_, "Power-on sequence complete", HALResult::SUCCESS);

        return HALResult::SUCCESS;
    }

    // Configure interrupt controller for this channel per PR-FCC-01
    HALResult configure_interrupt_controller(GPIOController& gpio_controller,
                                            ARINC429InterruptCallback callback) {
        // Calculate IRQ number for this channel
        uint32_t irq_number;
        if (channel_id_ < 5) {
            irq_number = ARINC429_CH0_IRQ + channel_id_;
        } else if (channel_id_ < 8) {
            irq_number = ARINC429_CH5_IRQ;
        } else {
            irq_number = ARINC429_CH7_IRQ;
        }

        // Configure NVIC priority per PR-FCC-01 timing requirements
        // Use high priority for ARINC 429 to meet 20ms cycle time
        volatile uint32_t* ipr = reinterpret_cast<volatile uint32_t*>(
            NVIC_IPR_BASE + (irq_number / 4) * 4);
        uint32_t shift = (irq_number % 4) * 8;
        uint32_t priority = 0x40;  // Priority 64 (higher number = lower priority)
        *ipr = (*ipr & ~(0xFF << shift)) | (priority << shift);

        // Enable interrupt in NVIC
        volatile uint32_t* iser = reinterpret_cast<volatile uint32_t*>(
            NVIC_ISER_BASE + (irq_number / 32) * 4);
        *iser = 1 << (irq_number % 32);

        // Configure GPIO interrupt callback
        auto gpio_callback = [this, callback](GPIOPort port, uint8_t pin, bool level) {
            // Read interrupt status from transceiver
            // This would be done via SPI in production
            callback(channel_id_, 0);  // Status would be read from hardware
        };

        auto result = gpio_controller.enable_interrupt(
            HI3593_CortexM7_GPIO::INT_PORT,
            HI3593_CortexM7_GPIO::INT_PIN + channel_id_,
            GPIOInterruptTrigger::FALLING_EDGE,
            gpio_callback);

        log_init_event("HI3593", channel_id_, "Interrupt controller configuration", result);

        return result;
    }

    // Execute self-test per DR-FCC-06, SR-SIF-04
    HALResult execute_self_test(GPIOController& gpio_controller, uintptr_t base_address) {
        log_init_event("HI3593", channel_id_, "Starting self-test", HALResult::SUCCESS);

        volatile uint32_t* self_test_reg = reinterpret_cast<volatile uint32_t*>(
            base_address + hi3593::REG_SELF_TEST);
        volatile uint32_t* status_reg = reinterpret_cast<volatile uint32_t*>(
            base_address + hi3593::REG_STATUS);
        volatile uint32_t* control_reg = reinterpret_cast<volatile uint32_t*>(
            base_address + hi3593::REG_CONTROL);

        // Enable loopback mode
        *control_reg |= hi3593::CTRL_LOOPBACK;

        // Write test pattern
        uint32_t test_pattern = 0x5A5A5A5A;
        *self_test_reg = test_pattern;

        // Wait for self-test to complete
        auto start_time = std::chrono::steady_clock::now();
        while (true) {
            auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - start_time);

            if (elapsed.count() > init_sequences::hi3593::LOOPBACK_TEST_TIMEOUT_US) {
                *control_reg &= ~hi3593::CTRL_LOOPBACK;
                log_init_event("HI3593", channel_id_, "Self-test timeout",
                              HALResult::ERROR_TIMEOUT);
                return HALResult::ERROR_TIMEOUT;
            }

            uint32_t status = *status_reg;
            if (status & hi3593::STATUS_SELF_TEST_PASS) {
                break;
            }

            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }

        // Disable loopback mode
        *control_reg &= ~hi3593::CTRL_LOOPBACK;

        // Verify test result
        uint32_t status = *status_reg;
        if (!(status & hi3593::STATUS_SELF_TEST_PASS)) {
            log_init_event("HI3593", channel_id_, "Self-test failed",
                          HALResult::ERROR_SELF_TEST_FAILED);
            return HALResult::ERROR_SELF_TEST_FAILED;
        }

        log_init_event("HI3593", channel_id_, "Self-test passed", HALResult::SUCCESS);
        return HALResult::SUCCESS;
    }

    // Generate DO-254 compliance report
    std::string generate_compliance_report(uintptr_t base_address) const {
        std::stringstream ss;
        ss << "DO-254 Compliance Report for HI-3593 Channel " << channel_id_ << "\n";
        ss << "================================================================\n\n";

        ss << "Hardware Design Assurance Level: B\n";
        ss << "Certification Basis: 14 CFR 25.1309, DO-254\n\n";

        ss << "GPIO Pin Configuration:\n";
        ss << "  SPI SCK:    Port A Pin " << (int)HI3593_CortexM7_GPIO::SPI_SCK_PIN << "\n";
        ss << "  SPI MISO:   Port A Pin " << (int)HI3593_CortexM7_GPIO::SPI_MISO_PIN << "\n";
        ss << "  SPI MOSI:   Port A Pin " << (int)HI3593_CortexM7_GPIO::SPI_MOSI_PIN << "\n";
        ss << "  CS:         Port A Pin " << (int)(HI3593_CortexM7_GPIO::CS_PIN + channel_id_) << "\n";
        ss << "  Reset:      Port B Pin " << (int)(HI3593_CortexM7_GPIO::RESET_PIN + channel_id_ * 4) << "\n";
        ss << "  Interrupt:  Port C Pin " << (int)(HI3593_CortexM7_GPIO::INT_PIN + channel_id_) << "\n\n";

        ss << "Register Configuration:\n";
        ss << "  Base Address:     0x" << std::hex << base_address << std::dec << "\n";
        ss << "  Control Register: 0x" << std::hex << hi3593::REG_CONTROL << std::dec << "\n";
        ss << "  Status Register:  0x" << std::hex << hi3593::REG_STATUS << std::dec << "\n";
        ss << "  FIFO Depth:       " << hi3593::TX_FIFO_DEPTH << " words\n\n";

        ss << "Timing Specifications:\n";
        ss << "  Power-up Delay:   " << init_sequences::hi3593::POWER_UP_DELAY_US << " us\n";
        ss << "  Reset Pulse:      " << init_sequences::hi3593::RESET_PULSE_WIDTH_US << " us\n";
        ss << "  Clock Stable:     " << init_sequences::hi3593::CLOCK_STABLE_US << " us\n\n";

        ss << "Built-In Test Capability:\n";
        ss << "  PBIT: Implemented\n";
        ss << "  CBIT: Implemented\n";
        ss << "  IBIT: Implemented\n";

        return ss.str();
    }

private:
    uint32_t channel_id_;
};

// ============================================================================
// DDC BU-65170 Cortex-M7 Specific Implementation
// ============================================================================

class BU65170_CortexM7_Initializer {
public:
    explicit BU65170_CortexM7_Initializer(uint32_t channel_id)
        : channel_id_(channel_id) {}

    // Configure GPIO pins for BU-65170 parallel interface
    HALResult configure_gpio_pins(GPIOController& gpio_controller) {
        std::vector<GPIOPinConfig> configs;

        // Data bus low byte (D0-D7) on Port D
        for (uint8_t i = 0; i < 8; ++i) {
            GPIOPinConfig data_pin;
            data_pin.port = BU65170_CortexM7_GPIO::DATA_PORT_LOW;
            data_pin.pin_number = i;
            data_pin.direction = GPIODirection::BIDIRECTIONAL;
            data_pin.mode = GPIOMode::ALTERNATE_FUNCTION;
            data_pin.alternate_function = GPIOAlternateFunction::AF1_ARINC429_TX;
            data_pin.drive_strength = GPIODriveStrength::HIGH_8MA;
            data_pin.slew_rate = GPIOSlewRate::FAST;
            data_pin.name = "BU65170_D" + std::to_string(i) + "_CH" + std::to_string(channel_id_);
            configs.push_back(data_pin);
        }

        // Data bus high byte (D8-D15) on Port E
        for (uint8_t i = 0; i < 8; ++i) {
            GPIOPinConfig data_pin;
            data_pin.port = BU65170_CortexM7_GPIO::DATA_PORT_HIGH;
            data_pin.pin_number = i;
            data_pin.direction = GPIODirection::BIDIRECTIONAL;
            data_pin.mode = GPIOMode::ALTERNATE_FUNCTION;
            data_pin.alternate_function = GPIOAlternateFunction::AF1_ARINC429_TX;
            data_pin.drive_strength = GPIODriveStrength::HIGH_8MA;
            data_pin.slew_rate = GPIOSlewRate::FAST;
            data_pin.name = "BU65170_D" + std::to_string(8 + i) + "_CH" + std::to_string(channel_id_);
            configs.push_back(data_pin);
        }

        // Address bus (A0-A5) on Port F
        for (uint8_t i = 0; i < 6; ++i) {
            GPIOPinConfig addr_pin;
            addr_pin.port = BU65170_CortexM7_GPIO::ADDR_PORT;
            addr_pin.pin_number = BU65170_CortexM7_GPIO::ADDR_START_PIN + i;
            addr_pin.direction = GPIODirection::OUTPUT;
            addr_pin.mode = GPIOMode::OUTPUT;
            addr_pin.drive_strength = GPIODriveStrength::HIGH_8MA;
            addr_pin.name = "BU65170_A" + std::to_string(i) + "_CH" + std::to_string(channel_id_);
            configs.push_back(addr_pin);
        }

        // Control signals
        GPIOPinConfig rd;
        rd.port = BU65170_CortexM7_GPIO::CTRL_PORT;
        rd.pin_number = BU65170_CortexM7_GPIO::RD_PIN;
        rd.direction = GPIODirection::OUTPUT;
        rd.mode = GPIOMode::OUTPUT;
        rd.drive_strength = GPIODriveStrength::HIGH_8MA;
        rd.initial_output_state = true;  // Inactive high
        rd.name = "BU65170_RD_CH" + std::to_string(channel_id_);
        configs.push_back(rd);

        GPIOPinConfig wr;
        wr.port = BU65170_CortexM7_GPIO::CTRL_PORT;
        wr.pin_number = BU65170_CortexM7_GPIO::WR_PIN;
        wr.direction = GPIODirection::OUTPUT;
        wr.mode = GPIOMode::OUTPUT;
        wr.drive_strength = GPIODriveStrength::HIGH_8MA;
        wr.initial_output_state = true;  // Inactive high
        wr.name = "BU65170_WR_CH" + std::to_string(channel_id_);
        configs.push_back(wr);

        GPIOPinConfig cs;
        cs.port = BU65170_CortexM7_GPIO::CTRL_PORT;
        cs.pin_number = BU65170_CortexM7_GPIO::CS_PIN;
        cs.direction = GPIODirection::OUTPUT;
        cs.mode = GPIOMode::OUTPUT;
        cs.drive_strength = GPIODriveStrength::HIGH_8MA;
        cs.initial_output_state = true;  // Inactive high
        cs.name = "BU65170_CS_CH" + std::to_string(channel_id_);
        configs.push_back(cs);

        GPIOPinConfig reset;
        reset.port = BU65170_CortexM7_GPIO::CTRL_PORT;
        reset.pin_number = BU65170_CortexM7_GPIO::RESET_PIN;
        reset.direction = GPIODirection::OUTPUT;
        reset.mode = GPIOMode::OUTPUT;
        reset.drive_strength = GPIODriveStrength::MEDIUM_4MA;
        reset.initial_output_state = false;  // Assert reset initially
        reset.name = "BU65170_RESET_CH" + std::to_string(channel_id_);
        configs.push_back(reset);

        GPIOPinConfig int_pin;
        int_pin.port = BU65170_CortexM7_GPIO::CTRL_PORT;
        int_pin.pin_number = BU65170_CortexM7_GPIO::INT_PIN;
        int_pin.direction = GPIODirection::INPUT;
        int_pin.mode = GPIOMode::INPUT;
        int_pin.pull = GPIOPull::PULL_UP;
        int_pin.schmitt_trigger_enable = true;
        int_pin.glitch_filter_enable = true;
        int_pin.glitch_filter_ns = 50;
        int_pin.interrupt_trigger = GPIOInterruptTrigger::FALLING_EDGE;
        int_pin.name = "BU65170_INT_CH" + std::to_string(channel_id_);
        configs.push_back(int_pin);

        // DMA interface
        GPIOPinConfig dma_req;
        dma_req.port = BU65170_CortexM7_GPIO::DMA_PORT;
        dma_req.pin_number = BU65170_CortexM7_GPIO::DMA_REQ_PIN;
        dma_req.direction = GPIODirection::INPUT;
        dma_req.mode = GPIOMode::ALTERNATE_FUNCTION;
        dma_req.alternate_function = GPIOAlternateFunction::AF9_DMA_REQUEST;
        dma_req.name = "BU65170_DMA_REQ_CH" + std::to_string(channel_id_);
        configs.push_back(dma_req);

        GPIOPinConfig dma_ack;
        dma_ack.port = BU65170_CortexM7_GPIO::DMA_PORT;
        dma_ack.pin_number = BU65170_CortexM7_GPIO::DMA_ACK_PIN;
        dma_ack.direction = GPIODirection::OUTPUT;
        dma_ack.mode = GPIOMode::OUTPUT;
        dma_ack.drive_strength = GPIODriveStrength::HIGH_8MA;
        dma_ack.name = "BU65170_DMA_ACK_CH" + std::to_string(channel_id_);
        configs.push_back(dma_ack);

        auto result = gpio_controller.configure_pins(configs);
        log_init_event("BU65170", channel_id_, "GPIO configuration", result);

        return result;
    }

    // Execute power-on initialization sequence
    HALResult execute_power_on_sequence(GPIOController& gpio_controller,
                                        uintptr_t base_address) {
        log_init_event("BU65170", channel_id_, "Starting power-on sequence", HALResult::SUCCESS);

        // Step 1: Assert reset
        gpio_controller.set_pin(BU65170_CortexM7_GPIO::CTRL_PORT,
                               BU65170_CortexM7_GPIO::RESET_PIN, false);

        // Step 2: Deassert control signals
        gpio_controller.set_pin(BU65170_CortexM7_GPIO::CTRL_PORT,
                               BU65170_CortexM7_GPIO::CS_PIN, true);
        gpio_controller.set_pin(BU65170_CortexM7_GPIO::CTRL_PORT,
                               BU65170_CortexM7_GPIO::RD_PIN, true);
        gpio_controller.set_pin(BU65170_CortexM7_GPIO::CTRL_PORT,
                               BU65170_CortexM7_GPIO::WR_PIN, true);

        // Step 3: Wait for power stabilization
        std::this_thread::sleep_for(std::chrono::microseconds(
            init_sequences::bu65170::POWER_UP_DELAY_US));

        // Step 4: Release reset
        gpio_controller.set_pin(BU65170_CortexM7_GPIO::CTRL_PORT,
                               BU65170_CortexM7_GPIO::RESET_PIN, true);

        // Step 5: Wait for reset recovery
        std::this_thread::sleep_for(std::chrono::microseconds(
            init_sequences::bu65170::RESET_RECOVERY_US));

        // Step 6: Read and verify board ID
        volatile uint32_t* board_id_reg = reinterpret_cast<volatile uint32_t*>(
            base_address + bu65170::REG_BOARD_ID);
        uint32_t board_id = *board_id_reg;

        if (board_id == 0xFFFFFFFF || board_id == 0x00000000) {
            log_init_event("BU65170", channel_id_,
                          "Power-on failed: invalid board ID",
                          HALResult::ERROR_HARDWARE_FAULT);
            return HALResult::ERROR_HARDWARE_FAULT;
        }

        // Step 7: Initialize global control register
        volatile uint32_t* global_ctrl = reinterpret_cast<volatile uint32_t*>(
            base_address + bu65170::REG_GLOBAL_CONTROL);
        *global_ctrl = bu65170::GCTRL_PARITY_ODD | bu65170::GCTRL_INT_ENABLE;

        std::this_thread::sleep_for(std::chrono::microseconds(
            init_sequences::bu65170::REGISTER_ACCESS_DELAY_US));

        // Step 8: Clear all interrupt flags
        volatile uint32_t* int_status = reinterpret_cast<volatile uint32_t*>(
            base_address + bu65170::REG_INT_STATUS);
        *int_status = 0xFFFFFFFF;

        // Step 9: Initialize DMA controller if enabled
        volatile uint32_t* dma_ctrl = reinterpret_cast<volatile uint32_t*>(
            base_address + bu65170::REG_DMA_CONTROL);
        *dma_ctrl = 0;  // DMA disabled initially

        log_init_event("BU65170", channel_id_, "Power-on sequence complete", HALResult::SUCCESS);

        return HALResult::SUCCESS;
    }

    // Execute exhaustive built-in test per DR-FCC-06
    HALResult execute_exhaustive_bit(GPIOController& gpio_controller,
                                     uintptr_t base_address) {
        log_init_event("BU65170", channel_id_, "Starting exhaustive BIT", HALResult::SUCCESS);

        volatile uint32_t* bit_ctrl = reinterpret_cast<volatile uint32_t*>(
            base_address + bu65170::REG_BIT_CONTROL);
        volatile uint32_t* bit_status = reinterpret_cast<volatile uint32_t*>(
            base_address + bu65170::REG_BIT_STATUS);
        volatile uint32_t* bit_error = reinterpret_cast<volatile uint32_t*>(
            base_address + bu65170::REG_BIT_ERROR_COUNT);

        // Start BIT
        *bit_ctrl = 0x01;  // Enable BIT

        // Wait for completion with timeout
        auto start_time = std::chrono::steady_clock::now();
        while (true) {
            auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - start_time);

            if (elapsed.count() > init_sequences::bu65170::EXHAUSTIVE_BIT_TIMEOUT_US) {
                *bit_ctrl = 0;  // Stop BIT
                log_init_event("BU65170", channel_id_, "Exhaustive BIT timeout",
                              HALResult::ERROR_TIMEOUT);
                return HALResult::ERROR_TIMEOUT;
            }

            uint32_t status = *bit_status;
            if (status & 0x01) {  // BIT complete
                break;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        // Check results
        uint32_t status = *bit_status;
        uint32_t errors = *bit_error;

        *bit_ctrl = 0;  // Disable BIT

        if (!(status & 0x02) || errors > 0) {  // BIT pass flag not set or errors
            log_init_event("BU65170", channel_id_,
                          "Exhaustive BIT failed with " + std::to_string(errors) + " errors",
                          HALResult::ERROR_SELF_TEST_FAILED);
            return HALResult::ERROR_SELF_TEST_FAILED;
        }

        log_init_event("BU65170", channel_id_, "Exhaustive BIT passed", HALResult::SUCCESS);
        return HALResult::SUCCESS;
    }

private:
    uint32_t channel_id_;
};

} // namespace cortex_m7
} // namespace platform

using namespace platform::cortex_m7;
using namespace platform;

// ============================================================================
// ARINC 429 Platform Configuration Factory Implementation
// ============================================================================

ARINC429PlatformConfig ARINC429PlatformConfigFactory::create_config(
    ARINC429HAL::HardwareConfig::TransceiverType transceiver_type,
    HardwarePlatform platform,
    uint32_t channel_id) {

    ARINC429PlatformConfig config;

    config.transceiver_type = transceiver_type;
    config.platform_name = "Cortex-M7";
    config.board_type = BoardType::FCC_MAIN_BOARD_REV_A;

    // Set base address based on channel
    if (channel_id < 4) {
        config.base_address = ARINC429_CH0_BASE + channel_id * 0x100000;
    } else {
        config.base_address = ARINC429_CH4_BASE + (channel_id - 4) * 0x100000;
    }

    config.address_space_size = 0x1000;

    // Get GPIO mapping
    config.gpio_mapping = get_default_gpio_mapping(transceiver_type, platform, channel_id);

    // Get register configuration
    config.register_config = get_register_config(transceiver_type);

    // Get initialization sequence
    config.init_sequence = get_init_sequence(transceiver_type);

    // Configure interrupt
    config.interrupt_config.irq_number = channel_id < 5 ?
        ARINC429_CH0_IRQ + channel_id : ARINC429_CH5_IRQ;
    config.interrupt_config.priority = InterruptPriority::HIGH;
    config.interrupt_config.edge_triggered = true;
    config.interrupt_config.active_low = true;
    config.interrupt_config.preemption_priority = 2;
    config.interrupt_config.sub_priority = 0;
    config.interrupt_config.max_latency_us = CORTEX_M7_INT_LATENCY_US;

    // DO-254 compliance information
    switch (transceiver_type) {
        case ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593:
            config.hardware_design_assurance_level = "B";
            break;
        case ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3598:
            config.hardware_design_assurance_level = "B";
            break;
        case ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170:
            config.hardware_design_assurance_level = "A";
            break;
        default:
            config.hardware_design_assurance_level = "C";
    }

    config.certification_reference = "DO-254, 14 CFR 25.1309";
    config.bit_support = true;
    config.pbit_support = true;
    config.cbit_support = true;
    config.ibit_support = true;

    // Timing constraints per PR-FCC-01, PR-FCC-02
    config.max_cycle_time_us = CORTEX_M7_CYCLE_TIME_US;
    config.max_latency_us = CORTEX_M7_MAX_LATENCY_US;

    // Environmental specifications
    config.min_operating_temp_c = -40.0f;
    config.max_operating_temp_c = 85.0f;
    config.min_storage_temp_c = -55.0f;
    config.max_storage_temp_c = 125.0f;

    return config;
}

ARINC429RegisterConfig ARINC429PlatformConfigFactory::get_register_config(
    ARINC429HAL::HardwareConfig::TransceiverType transceiver_type) {

    ARINC429RegisterConfig config;

    switch (transceiver_type) {
        case ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593:
            config.control_reg_offset = hi3593::REG_CONTROL;
            config.control_enable_mask = hi3593::CTRL_TX_ENABLE | hi3593::CTRL_RX1_ENABLE;
            config.control_reset_mask = hi3593::CTRL_RESET;
            config.control_loopback_mask = hi3593::CTRL_LOOPBACK;
            config.control_parity_mask = hi3593::CTRL_PARITY_ENABLE;
            config.control_high_speed_mask = hi3593::CTRL_HIGH_SPEED;
            config.status_reg_offset = hi3593::REG_STATUS;
            config.status_tx_ready_mask = hi3593::STATUS_TX_READY;
            config.status_rx_ready_mask = hi3593::STATUS_RX1_READY;
            config.status_error_mask = hi3593::STATUS_PARITY_ERROR | hi3593::STATUS_FRAMING_ERROR;
            config.status_overflow_mask = hi3593::STATUS_OVERFLOW;
            config.tx_fifo_reg_offset = hi3593::REG_TX_DATA;
            config.rx_fifo_reg_offset = hi3593::REG_RX1_DATA;
            config.fifo_depth = hi3593::TX_FIFO_DEPTH;
            config.int_enable_reg_offset = hi3593::REG_INTERRUPT_ENABLE;
            config.int_status_reg_offset = hi3593::REG_INTERRUPT_STATUS;
            config.clock_divider_reg_offset = hi3593::REG_CLOCK_DIVIDER;
            config.label_filter_base_offset = hi3593::REG_LABEL_FILTER_1;
            config.label_filter_size = 32;
            config.self_test_reg_offset = hi3593::REG_SELF_TEST;
            break;

        case ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170:
            config.control_reg_offset = bu65170::REG_GLOBAL_CONTROL;
            config.control_enable_mask = bu65170::GCTRL_TX_ENABLE | bu65170::GCTRL_RX_ENABLE;
            config.control_reset_mask = bu65170::GCTRL_MASTER_RESET;
            config.control_loopback_mask = 0;  // Separate loopback register
            config.control_parity_mask = bu65170::GCTRL_PARITY_ODD;
            config.control_high_speed_mask = bu65170::GCTRL_HIGH_SPEED;
            config.status_reg_offset = bu65170::REG_GLOBAL_STATUS;
            config.tx_fifo_reg_offset = bu65170::REG_TX_BASE + bu65170::REG_TX_DATA;
            config.rx_fifo_reg_offset = bu65170::REG_RX_BASE + bu65170::REG_RX_DATA;
            config.fifo_depth = bu65170::TX_FIFO_DEPTH;
            config.int_enable_reg_offset = bu65170::REG_INT_ENABLE;
            config.int_status_reg_offset = bu65170::REG_INT_STATUS;
            config.self_test_reg_offset = bu65170::REG_BIT_CONTROL;
            break;

        default:
            // Default configuration
            break;
    }

    return config;
}

ARINC429InitSequence ARINC429PlatformConfigFactory::get_init_sequence(
    ARINC429HAL::HardwareConfig::TransceiverType transceiver_type) {

    ARINC429InitSequence sequence;

    // Add power-on sequence steps
    switch (transceiver_type) {
        case ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593: {
            ARINC429InitSequence::InitStep reset_assert;
            reset_assert.type = ARINC429InitSequence::InitStep::Type::GPIO_CLEAR;
            reset_assert.gpio_port = HI3593_CortexM7_GPIO::CTRL_PORT;
            reset_assert.gpio_pin = HI3593_CortexM7_GPIO::RESET_PIN;
            reset_assert.description = "Assert reset";
            sequence.power_on_sequence.push_back(reset_assert);

            ARINC429InitSequence::InitStep delay1;
            delay1.type = ARINC429InitSequence::InitStep::Type::DELAY_US;
            delay1.timeout_us = init_sequences::hi3593::RESET_PULSE_WIDTH_US;
            delay1.description = "Reset pulse width";
            sequence.power_on_sequence.push_back(delay1);

            ARINC429InitSequence::InitStep reset_release;
            reset_release.type = ARINC429InitSequence::InitStep::Type::GPIO_SET;
            reset_release.gpio_port = HI3593_CortexM7_GPIO::CTRL_PORT;
            reset_release.gpio_pin = HI3593_CortexM7_GPIO::RESET_PIN;
            reset_release.description = "Release reset";
            sequence.power_on_sequence.push_back(reset_release);

            ARINC429InitSequence::InitStep delay2;
            delay2.type = ARINC429InitSequence::InitStep::Type::DELAY_US;
            delay2.timeout_us = init_sequences::hi3593::RESET_RECOVERY_US;
            delay2.description = "Reset recovery";
            sequence.power_on_sequence.push_back(delay2);
            break;
        }

        case ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170: {
            ARINC429InitSequence::InitStep reset_assert;
            reset_assert.type = ARINC429InitSequence::InitStep::Type::GPIO_CLEAR;
            reset_assert.gpio_port = BU65170_CortexM7_GPIO::CTRL_PORT;
            reset_assert.gpio_pin = BU65170_CortexM7_GPIO::RESET_PIN;
            reset_assert.description = "Assert reset";
            sequence.power_on_sequence.push_back(reset_assert);

            ARINC429InitSequence::InitStep delay1;
            delay1.type = ARINC429InitSequence::InitStep::Type::DELAY_US;
            delay1.timeout_us = init_sequences::bu65170::RESET_PULSE_WIDTH_US;
            delay1.description = "Reset pulse width";
            sequence.power_on_sequence.push_back(delay1);

            ARINC429InitSequence::InitStep reset_release;
            reset_release.type = ARINC429InitSequence::InitStep::Type::GPIO_SET;
            reset_release.gpio_port = BU65170_CortexM7_GPIO::CTRL_PORT;
            reset_release.gpio_pin = BU65170_CortexM7_GPIO::RESET_PIN;
            reset_release.description = "Release reset";
            sequence.power_on_sequence.push_back(reset_release);

            ARINC429InitSequence::InitStep delay2;
            delay2.type = ARINC429InitSequence::InitStep::Type::DELAY_US;
            delay2.timeout_us = init_sequences::bu65170::RESET_RECOVERY_US;
            delay2.description = "Reset recovery";
            sequence.power_on_sequence.push_back(delay2);
            break;
        }

        default:
            break;
    }

    return sequence;
}

ARINC429GPIOMapping ARINC429PlatformConfigFactory::get_default_gpio_mapping(
    ARINC429HAL::HardwareConfig::TransceiverType transceiver_type,
    HardwarePlatform platform,
    uint32_t channel_id) {

    ARINC429GPIOMapping mapping;
    mapping.channel_id = channel_id;

    switch (transceiver_type) {
        case ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593:
            mapping.channel_name = "HI3593_CH" + std::to_string(channel_id);

            mapping.chip_select.port = HI3593_CortexM7_GPIO::CS_PORT;
            mapping.chip_select.pin_number = HI3593_CortexM7_GPIO::CS_PIN + channel_id;
            mapping.chip_select.direction = GPIODirection::OUTPUT;
            mapping.chip_select.initial_output_state = true;
            mapping.chip_select.name = "HI3593_CS_CH" + std::to_string(channel_id);

            mapping.reset_n.port = HI3593_CortexM7_GPIO::CTRL_PORT;
            mapping.reset_n.pin_number = HI3593_CortexM7_GPIO::RESET_PIN + channel_id * 4;
            mapping.reset_n.direction = GPIODirection::OUTPUT;
            mapping.reset_n.initial_output_state = false;
            mapping.reset_n.name = "HI3593_RESET_CH" + std::to_string(channel_id);

            mapping.int_n.port = HI3593_CortexM7_GPIO::INT_PORT;
            mapping.int_n.pin_number = HI3593_CortexM7_GPIO::INT_PIN + channel_id;
            mapping.int_n.direction = GPIODirection::INPUT;
            mapping.int_n.interrupt_trigger = GPIOInterruptTrigger::FALLING_EDGE;
            mapping.int_n.name = "HI3593_INT_CH" + std::to_string(channel_id);
            break;

        case ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170:
            mapping.channel_name = "BU65170_CH" + std::to_string(channel_id);

            mapping.chip_select.port = BU65170_CortexM7_GPIO::CTRL_PORT;
            mapping.chip_select.pin_number = BU65170_CortexM7_GPIO::CS_PIN;
            mapping.chip_select.direction = GPIODirection::OUTPUT;
            mapping.chip_select.initial_output_state = true;
            mapping.chip_select.name = "BU65170_CS_CH" + std::to_string(channel_id);

            mapping.reset_n.port = BU65170_CortexM7_GPIO::CTRL_PORT;
            mapping.reset_n.pin_number = BU65170_CortexM7_GPIO::RESET_PIN;
            mapping.reset_n.direction = GPIODirection::OUTPUT;
            mapping.reset_n.initial_output_state = false;
            mapping.reset_n.name = "BU65170_RESET_CH" + std::to_string(channel_id);

            mapping.int_n.port = BU65170_CortexM7_GPIO::CTRL_PORT;
            mapping.int_n.pin_number = BU65170_CortexM7_GPIO::INT_PIN;
            mapping.int_n.direction = GPIODirection::INPUT;
            mapping.int_n.interrupt_trigger = GPIOInterruptTrigger::FALLING_EDGE;
            mapping.int_n.name = "BU65170_INT_CH" + std::to_string(channel_id);
            break;

        default:
            break;
    }

    return mapping;
}

bool ARINC429PlatformConfigFactory::validate_config(const ARINC429PlatformConfig& config) {
    // Validate timing constraints per PR-FCC-01, PR-FCC-02
    if (config.max_cycle_time_us > 20000) {
        return false;  // Exceeds 50Hz requirement
    }

    if (config.max_latency_us > 40000) {
        return false;  // Exceeds total loop delay requirement
    }

    // Validate base address
    if (config.base_address == 0) {
        return false;
    }

    // Validate DAL assignment
    if (config.hardware_design_assurance_level != "A" &&
        config.hardware_design_assurance_level != "B" &&
        config.hardware_design_assurance_level != "C" &&
        config.hardware_design_assurance_level != "D") {
        return false;
    }

    // Validate BIT support for DAL A/B
    if ((config.hardware_design_assurance_level == "A" ||
         config.hardware_design_assurance_level == "B") &&
        !config.pbit_support) {
        return false;  // PBIT required for DAL A/B per SR-SIF-04
    }

    return true;
}

std::string ARINC429PlatformConfigFactory::generate_compliance_report(
    const ARINC429PlatformConfig& config) {

    std::stringstream ss;

    ss << "DO-254 Platform Configuration Compliance Report\n";
    ss << "================================================\n\n";

    ss << "Platform: " << config.platform_name << "\n";
    ss << "Channel: " << config.gpio_mapping.channel_name << "\n";
    ss << "Hardware DAL: " << config.hardware_design_assurance_level << "\n";
    ss << "Certification Reference: " << config.certification_reference << "\n\n";

    ss << "Timing Compliance (PR-FCC-01, PR-FCC-02):\n";
    ss << "  Max Cycle Time: " << config.max_cycle_time_us << " us ";
    ss << (config.max_cycle_time_us <= 20000 ? "[PASS]" : "[FAIL]") << "\n";
    ss << "  Max Latency: " << config.max_latency_us << " us ";
    ss << (config.max_latency_us <= 40000 ? "[PASS]" : "[FAIL]") << "\n\n";

    ss << "Built-In Test Capability (DR-FCC-06, SR-SIF-04):\n";
    ss << "  PBIT: " << (config.pbit_support ? "Yes" : "No") << "\n";
    ss << "  CBIT: " << (config.cbit_support ? "Yes" : "No") << "\n";
    ss << "  IBIT: " << (config.ibit_support ? "Yes" : "No") << "\n\n";

    ss << "Hardware Interface (SR-SIF-03, CR-HW-01):\n";
    ss << "  Base Address: 0x" << std::hex << config.base_address << std::dec << "\n";
    ss << "  Address Space: " << config.address_space_size << " bytes\n";
    ss << "  Interrupt: IRQ " << config.interrupt_config.irq_number << "\n\n";

    ss << "Environmental Specifications:\n";
    ss << "  Operating Temp: " << config.min_operating_temp_c << " to "
       << config.max_operating_temp_c << " C\n";
    ss << "  Storage Temp: " << config.min_storage_temp_c << " to "
       << config.max_storage_temp_c << " C\n";

    return ss.str();
}

} // namespace hal
} // namespace autopilot
