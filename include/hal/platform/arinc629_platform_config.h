// ARINC 629 Platform-Specific Hardware Configuration
// DO-254 Level A/B Compliant Register and GPIO Definitions per SR-SIF-03, CR-HW-01
// Requirement References: IR-FCC-01, IR-FCC-05, IR-SIF-02, PR-FCC-01, PR-FCC-02

#pragma once

#include "../gpio_controller.h"
#include "../arinc629_hardware_drivers.h"
#include <cstdint>
#include <array>
#include <map>

namespace autopilot {
namespace hal {
namespace platform {

// ============================================================================
// Cortex-M7 Platform Configuration for ARINC 629
// Target: STM32H7 series, i.MX RT1170, or similar high-performance MCU
// ============================================================================

namespace cortex_m7 {

// ARINC 629 Controller Memory-Mapped Base Addresses
// Configurable for FMC external memory interface
constexpr uintptr_t ARINC629_CH0_BASE = 0x68000000;
constexpr uintptr_t ARINC629_CH1_BASE = 0x68100000;
constexpr uintptr_t ARINC629_CH2_BASE = 0x68200000;
constexpr uintptr_t ARINC629_CH3_BASE = 0x68300000;

// IRQ Numbers for ARINC 629 channels
constexpr uint32_t ARINC629_CH0_IRQ = 50;
constexpr uint32_t ARINC629_CH1_IRQ = 51;
constexpr uint32_t ARINC629_CH2_IRQ = 52;
constexpr uint32_t ARINC629_CH3_IRQ = 53;

// Timing Requirements per PR-FCC-01, PR-FCC-02
constexpr uint32_t ARINC629_BUS_CYCLE_US = 20000;
constexpr uint32_t ARINC629_SYNC_GAP_US = 50;
constexpr uint32_t ARINC629_MSG_GAP_US = 10;
constexpr uint32_t ARINC629_MAX_LATENCY_US = 40000;
constexpr uint32_t ARINC629_INT_LATENCY_US = 5;

// Honeywell HI-6130 GPIO Pin Assignments for Cortex-M7 Platform
struct HI6130_CortexM7_GPIO {
    // Parallel interface (memory-mapped via FMC)
    static constexpr GPIOPort DATA_PORT_LOW = GPIOPort::PORT_D;
    static constexpr GPIOPort DATA_PORT_HIGH = GPIOPort::PORT_E;

    static constexpr GPIOPort ADDR_PORT = GPIOPort::PORT_F;
    static constexpr uint8_t ADDR_START_PIN = 0;

    static constexpr GPIOPort CTRL_PORT = GPIOPort::PORT_G;
    static constexpr uint8_t RD_PIN = 0;
    static constexpr uint8_t WR_PIN = 1;
    static constexpr uint8_t CS_PIN = 2;
    static constexpr uint8_t RESET_PIN = 3;
    static constexpr uint8_t INT_PIN = 4;

    static constexpr GPIOPort STATUS_PORT = GPIOPort::PORT_H;
    static constexpr uint8_t READY_PIN = 0;
    static constexpr uint8_t ERROR_PIN = 1;
    static constexpr uint8_t TX_ACTIVE_PIN = 2;
    static constexpr uint8_t RX_ACTIVE_PIN = 3;
    static constexpr uint8_t SYNC_VALID_PIN = 4;
    static constexpr uint8_t BUS_ACTIVE_PIN = 5;
};

// DDC BU-65169 GPIO Pin Assignments for Cortex-M7 Platform
struct BU65169_CortexM7_GPIO {
    // Parallel interface (memory-mapped via FMC)
    static constexpr GPIOPort DATA_PORT_LOW = GPIOPort::PORT_D;
    static constexpr GPIOPort DATA_PORT_HIGH = GPIOPort::PORT_E;

    static constexpr GPIOPort ADDR_PORT = GPIOPort::PORT_F;
    static constexpr uint8_t ADDR_START_PIN = 0;

    static constexpr GPIOPort CTRL_PORT = GPIOPort::PORT_G;
    static constexpr uint8_t RD_PIN = 4;
    static constexpr uint8_t WR_PIN = 5;
    static constexpr uint8_t CS_PIN = 6;
    static constexpr uint8_t RESET_PIN = 7;

    // Dual channel interrupt support
    static constexpr GPIOPort INT_PORT = GPIOPort::PORT_H;
    static constexpr uint8_t INT_CHA_PIN = 6;
    static constexpr uint8_t INT_CHB_PIN = 7;
    static constexpr uint8_t INT_DMA_PIN = 8;
    static constexpr uint8_t INT_ERROR_PIN = 9;

    static constexpr GPIOPort STATUS_PORT = GPIOPort::PORT_I;
    static constexpr uint8_t CHA_READY_PIN = 0;
    static constexpr uint8_t CHA_ACTIVE_PIN = 1;
    static constexpr uint8_t CHB_READY_PIN = 2;
    static constexpr uint8_t CHB_ACTIVE_PIN = 3;
    static constexpr uint8_t SYNC_VALID_PIN = 4;
    static constexpr uint8_t ERROR_PIN = 5;
};

// DMA Configuration for ARINC 629 high-throughput transfers
struct ARINC629_CortexM7_DMA {
    static constexpr uint8_t TX_DMA_STREAM = 0;
    static constexpr uint8_t RX_DMA_STREAM = 1;
    static constexpr uint8_t TX_DMA_CHANNEL = 4;
    static constexpr uint8_t RX_DMA_CHANNEL = 5;
    static constexpr uint32_t DMA_PRIORITY = 2;
    static constexpr uint32_t TX_BUFFER_SIZE = 4096;
    static constexpr uint32_t RX_BUFFER_SIZE = 8192;
};

// NVIC Priority Configuration for ARINC 629
struct ARINC629_CortexM7_NVIC {
    static constexpr uint8_t INT_PRIORITY = 2;
    static constexpr uint8_t DMA_PRIORITY = 3;
    static constexpr uint8_t ERROR_PRIORITY = 1;
};

} // namespace cortex_m7

// ============================================================================
// PowerPC Platform Configuration for ARINC 629
// Target: NXP QorIQ P2020, MPC8548, or similar aerospace-grade processor
// ============================================================================

namespace powerpc {

// ARINC 629 Controller Memory-Mapped Base Addresses
// Local Bus Controller (LBC) address space
constexpr uintptr_t ARINC629_CH0_BASE = 0xF8000000;
constexpr uintptr_t ARINC629_CH1_BASE = 0xF8100000;
constexpr uintptr_t ARINC629_CH2_BASE = 0xF8200000;
constexpr uintptr_t ARINC629_CH3_BASE = 0xF8300000;

// IRQ Numbers for ARINC 629 channels (MPIC external interrupts)
constexpr uint32_t ARINC629_CH0_IRQ = 0;
constexpr uint32_t ARINC629_CH1_IRQ = 1;
constexpr uint32_t ARINC629_CH2_IRQ = 2;
constexpr uint32_t ARINC629_CH3_IRQ = 3;

// Timing Requirements per PR-FCC-01, PR-FCC-02
constexpr uint32_t ARINC629_BUS_CYCLE_US = 20000;
constexpr uint32_t ARINC629_SYNC_GAP_US = 50;
constexpr uint32_t ARINC629_MSG_GAP_US = 10;
constexpr uint32_t ARINC629_MAX_LATENCY_US = 40000;
constexpr uint32_t ARINC629_INT_LATENCY_US = 3;

// GPIO Controller Base Addresses for QorIQ
constexpr uintptr_t GPIO1_BASE = 0xFFE0F000;
constexpr uintptr_t GPIO2_BASE = 0xFFE0F100;

// GPIO Register Offsets
constexpr uint32_t GPIO_GPDIR_OFFSET = 0x00;
constexpr uint32_t GPIO_GPODR_OFFSET = 0x04;
constexpr uint32_t GPIO_GPDAT_OFFSET = 0x08;
constexpr uint32_t GPIO_GPIER_OFFSET = 0x0C;
constexpr uint32_t GPIO_GPIMR_OFFSET = 0x10;
constexpr uint32_t GPIO_GPICR_OFFSET = 0x14;

// Honeywell HI-6130 GPIO Assignments for PowerPC
struct HI6130_PowerPC_GPIO {
    static constexpr uintptr_t GPIO_BASE = GPIO1_BASE;

    static constexpr uint8_t RESET_PIN = 0;
    static constexpr uint8_t CS_PIN = 1;
    static constexpr uint8_t RD_PIN = 2;
    static constexpr uint8_t WR_PIN = 3;
    static constexpr uint8_t INT_PIN = 4;

    static constexpr uint8_t READY_PIN = 8;
    static constexpr uint8_t ERROR_PIN = 9;
    static constexpr uint8_t TX_ACTIVE_PIN = 10;
    static constexpr uint8_t RX_ACTIVE_PIN = 11;
    static constexpr uint8_t SYNC_VALID_PIN = 12;
    static constexpr uint8_t BUS_ACTIVE_PIN = 13;
};

// DDC BU-65169 GPIO Assignments for PowerPC
struct BU65169_PowerPC_GPIO {
    static constexpr uintptr_t GPIO_BASE = GPIO2_BASE;

    static constexpr uint8_t RESET_PIN = 0;
    static constexpr uint8_t CS_PIN = 1;
    static constexpr uint8_t RD_PIN = 2;
    static constexpr uint8_t WR_PIN = 3;
    static constexpr uint8_t INT_CHA_PIN = 4;
    static constexpr uint8_t INT_CHB_PIN = 5;
    static constexpr uint8_t INT_DMA_PIN = 6;
    static constexpr uint8_t INT_ERROR_PIN = 7;

    static constexpr uint8_t CHA_READY_PIN = 8;
    static constexpr uint8_t CHA_ACTIVE_PIN = 9;
    static constexpr uint8_t CHB_READY_PIN = 10;
    static constexpr uint8_t CHB_ACTIVE_PIN = 11;
    static constexpr uint8_t SYNC_VALID_PIN = 12;
    static constexpr uint8_t ERROR_PIN = 13;
};

// DMA Configuration for ARINC 629
struct ARINC629_PowerPC_DMA {
    static constexpr uint8_t TX_DMA_CHANNEL = 0;
    static constexpr uint8_t RX_DMA_CHANNEL = 1;
    static constexpr uint32_t TX_BUFFER_SIZE = 4096;
    static constexpr uint32_t RX_BUFFER_SIZE = 8192;
};

// MPIC Priority Configuration for ARINC 629
struct ARINC629_PowerPC_MPIC {
    static constexpr uint8_t INT_PRIORITY = 8;
    static constexpr uint8_t DMA_PRIORITY = 7;
    static constexpr uint8_t ERROR_PRIORITY = 9;
};

// Local Bus Controller (LBC) Configuration
struct ARINC629_PowerPC_LBC {
    static constexpr uint32_t BR_PS_16BIT = 0x00000800;
    static constexpr uint32_t BR_MS_GPCM = 0x00000000;
    static constexpr uint32_t BR_V = 0x00000001;

    static constexpr uint32_t OR_AM_1MB = 0xFFF00000;
    static constexpr uint32_t OR_CSNT = 0x00000100;
    static constexpr uint32_t OR_ACS_HALF = 0x00000600;
    static constexpr uint32_t OR_XACS = 0x00000040;
    static constexpr uint32_t OR_SCY_4 = 0x00000040;
    static constexpr uint32_t OR_TRLX = 0x00000020;
    static constexpr uint32_t OR_EHTR = 0x00000010;
};

} // namespace powerpc

// ============================================================================
// Common ARINC 629 Configuration Structures
// ============================================================================

// Hardware configuration structure for ARINC 629 initialization
struct ARINC629HardwareConfig {
    uintptr_t base_address;
    uint32_t irq_number;
    uint8_t terminal_id;
    bool enable_dma;
    bool enable_redundancy;
    uint32_t bus_cycle_us;
    uint32_t sync_gap_us;
    uint32_t msg_gap_us;

    enum class Protocol {
        BASIC,
        COMBINED,
        PERIODIC
    } protocol;

    ARINC629HAL::HardwareConfig::ControllerType controller_type;
};

// Channel configuration for dual-channel controllers
struct ARINC629ChannelConfig {
    bool enabled;
    bool tx_enabled;
    bool rx_enabled;
    bool monitor_enabled;
    uint8_t priority;
    uint32_t tx_buffer_size;
    uint32_t rx_buffer_size;
};

// Platform initialization result
struct ARINC629PlatformInitResult {
    bool success;
    HALResult status;
    uint32_t detected_firmware_version;
    uint32_t detected_board_id;
    std::string error_message;
};

// Platform-specific initialization functions
ARINC629PlatformInitResult initialize_arinc629_cortex_m7(
    const ARINC629HardwareConfig& config,
    ARINC629HAL* hal);

ARINC629PlatformInitResult initialize_arinc629_powerpc(
    const ARINC629HardwareConfig& config,
    ARINC629HAL* hal);

// GPIO initialization helpers
void configure_hi6130_gpio_cortex_m7();
void configure_bu65169_gpio_cortex_m7();
void configure_hi6130_gpio_powerpc();
void configure_bu65169_gpio_powerpc();

// Interrupt configuration helpers
void configure_arinc629_interrupts_cortex_m7(uint32_t channel, uint8_t priority);
void configure_arinc629_interrupts_powerpc(uint32_t channel, uint8_t priority);

// DMA configuration helpers
void configure_arinc629_dma_cortex_m7(uint32_t channel,
                                      uintptr_t tx_buffer, uint32_t tx_size,
                                      uintptr_t rx_buffer, uint32_t rx_size);
void configure_arinc629_dma_powerpc(uint32_t channel,
                                    uintptr_t tx_buffer, uint32_t tx_size,
                                    uintptr_t rx_buffer, uint32_t rx_size);

} // namespace platform
} // namespace hal
} // namespace autopilot
