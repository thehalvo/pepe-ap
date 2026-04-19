// ARINC 429 Platform-Specific Hardware Configuration
// DO-254 Level A/B Compliant Register and GPIO Definitions per SR-SIF-03, CR-HW-01
// Requirement References: IR-FCC-01, IR-SIF-01, IR-SIF-02, PR-FCC-01, PR-FCC-02

#pragma once

#include "../gpio_controller.h"
#include "../arinc429_hardware_drivers.h"
#include <cstdint>
#include <array>
#include <map>

namespace autopilot {
namespace hal {
namespace platform {

// ============================================================================
// Cortex-M7 Platform Configuration for ARINC 429
// Target: STM32H7 series, i.MX RT1170, or similar high-performance MCU
// ============================================================================

namespace cortex_m7 {

// GPIO Port Base Addresses for STM32H7
constexpr uintptr_t GPIO_BASE_ADDR = 0x58020000;
constexpr uintptr_t GPIOA_BASE = GPIO_BASE_ADDR + 0x0000;
constexpr uintptr_t GPIOB_BASE = GPIO_BASE_ADDR + 0x0400;
constexpr uintptr_t GPIOC_BASE = GPIO_BASE_ADDR + 0x0800;
constexpr uintptr_t GPIOD_BASE = GPIO_BASE_ADDR + 0x0C00;
constexpr uintptr_t GPIOE_BASE = GPIO_BASE_ADDR + 0x1000;
constexpr uintptr_t GPIOF_BASE = GPIO_BASE_ADDR + 0x1400;
constexpr uintptr_t GPIOG_BASE = GPIO_BASE_ADDR + 0x1800;
constexpr uintptr_t GPIOH_BASE = GPIO_BASE_ADDR + 0x1C00;
constexpr uintptr_t GPIOI_BASE = GPIO_BASE_ADDR + 0x2000;
constexpr uintptr_t GPIOJ_BASE = GPIO_BASE_ADDR + 0x2400;
constexpr uintptr_t GPIOK_BASE = GPIO_BASE_ADDR + 0x2800;

// GPIO Register Offsets (STM32H7 compatible)
constexpr uint32_t GPIO_MODER_OFFSET   = 0x00;  // Mode register
constexpr uint32_t GPIO_OTYPER_OFFSET  = 0x04;  // Output type register
constexpr uint32_t GPIO_OSPEEDR_OFFSET = 0x08;  // Output speed register
constexpr uint32_t GPIO_PUPDR_OFFSET   = 0x0C;  // Pull-up/pull-down register
constexpr uint32_t GPIO_IDR_OFFSET     = 0x10;  // Input data register
constexpr uint32_t GPIO_ODR_OFFSET     = 0x14;  // Output data register
constexpr uint32_t GPIO_BSRR_OFFSET    = 0x18;  // Bit set/reset register
constexpr uint32_t GPIO_LCKR_OFFSET    = 0x1C;  // Configuration lock register
constexpr uint32_t GPIO_AFRL_OFFSET    = 0x20;  // Alternate function low register
constexpr uint32_t GPIO_AFRH_OFFSET    = 0x24;  // Alternate function high register

// GPIO Mode values
constexpr uint32_t GPIO_MODE_INPUT  = 0x00;
constexpr uint32_t GPIO_MODE_OUTPUT = 0x01;
constexpr uint32_t GPIO_MODE_AF     = 0x02;
constexpr uint32_t GPIO_MODE_ANALOG = 0x03;

// GPIO Output Speed values
constexpr uint32_t GPIO_SPEED_LOW      = 0x00;
constexpr uint32_t GPIO_SPEED_MEDIUM   = 0x01;
constexpr uint32_t GPIO_SPEED_HIGH     = 0x02;
constexpr uint32_t GPIO_SPEED_VERY_HIGH = 0x03;

// GPIO Pull-up/Pull-down values
constexpr uint32_t GPIO_PUPD_NONE     = 0x00;
constexpr uint32_t GPIO_PUPD_PULLUP   = 0x01;
constexpr uint32_t GPIO_PUPD_PULLDOWN = 0x02;

// NVIC Base Address and Configuration
constexpr uintptr_t NVIC_BASE = 0xE000E100;
constexpr uintptr_t NVIC_ISER_BASE = NVIC_BASE + 0x000;  // Interrupt Set Enable
constexpr uintptr_t NVIC_ICER_BASE = NVIC_BASE + 0x080;  // Interrupt Clear Enable
constexpr uintptr_t NVIC_ISPR_BASE = NVIC_BASE + 0x100;  // Interrupt Set Pending
constexpr uintptr_t NVIC_ICPR_BASE = NVIC_BASE + 0x180;  // Interrupt Clear Pending
constexpr uintptr_t NVIC_IABR_BASE = NVIC_BASE + 0x200;  // Interrupt Active Bit
constexpr uintptr_t NVIC_IPR_BASE  = NVIC_BASE + 0x300;  // Interrupt Priority

// EXTI Base Address for GPIO interrupts
constexpr uintptr_t EXTI_BASE = 0x58000000;
constexpr uint32_t EXTI_RTSR1_OFFSET = 0x00;   // Rising trigger selection
constexpr uint32_t EXTI_FTSR1_OFFSET = 0x04;   // Falling trigger selection
constexpr uint32_t EXTI_SWIER1_OFFSET = 0x08;  // Software interrupt event
constexpr uint32_t EXTI_D3PMR1_OFFSET = 0x0C;  // Pending mask
constexpr uint32_t EXTI_D3PCR1L_OFFSET = 0x10; // Pending clear
constexpr uint32_t EXTI_CPUIMR1_OFFSET = 0x80; // CPU interrupt mask
constexpr uint32_t EXTI_CPUEMR1_OFFSET = 0x84; // CPU event mask
constexpr uint32_t EXTI_CPUPR1_OFFSET = 0x88;  // CPU pending

// SPI Base Addresses for ARINC 429 transceiver communication
constexpr uintptr_t SPI1_BASE = 0x40013000;
constexpr uintptr_t SPI2_BASE = 0x40003800;
constexpr uintptr_t SPI3_BASE = 0x40003C00;
constexpr uintptr_t SPI4_BASE = 0x40013400;
constexpr uintptr_t SPI5_BASE = 0x40015000;
constexpr uintptr_t SPI6_BASE = 0x58001400;

// DMA Configuration for high-throughput ARINC 429 transfers per PR-FCC-01
constexpr uintptr_t DMA1_BASE = 0x40020000;
constexpr uintptr_t DMA2_BASE = 0x40020400;
constexpr uintptr_t BDMA_BASE = 0x58025400;
constexpr uintptr_t DMAMUX1_BASE = 0x40020800;
constexpr uintptr_t DMAMUX2_BASE = 0x58025800;

// ARINC 429 Transceiver Memory-Mapped Base Addresses
// Configurable for FMC external memory interface or SPI-based access
constexpr uintptr_t ARINC429_CH0_BASE = 0x60000000;  // FMC Bank 1
constexpr uintptr_t ARINC429_CH1_BASE = 0x60100000;
constexpr uintptr_t ARINC429_CH2_BASE = 0x60200000;
constexpr uintptr_t ARINC429_CH3_BASE = 0x60300000;
constexpr uintptr_t ARINC429_CH4_BASE = 0x64000000;  // FMC Bank 2
constexpr uintptr_t ARINC429_CH5_BASE = 0x64100000;
constexpr uintptr_t ARINC429_CH6_BASE = 0x64200000;
constexpr uintptr_t ARINC429_CH7_BASE = 0x64300000;

// IRQ Numbers for ARINC 429 channels (EXTI lines)
constexpr uint32_t ARINC429_CH0_IRQ = 6;   // EXTI0
constexpr uint32_t ARINC429_CH1_IRQ = 7;   // EXTI1
constexpr uint32_t ARINC429_CH2_IRQ = 8;   // EXTI2
constexpr uint32_t ARINC429_CH3_IRQ = 9;   // EXTI3
constexpr uint32_t ARINC429_CH4_IRQ = 10;  // EXTI4
constexpr uint32_t ARINC429_CH5_IRQ = 23;  // EXTI9_5
constexpr uint32_t ARINC429_CH6_IRQ = 23;
constexpr uint32_t ARINC429_CH7_IRQ = 40;  // EXTI15_10

// Timing Requirements per PR-FCC-01, PR-FCC-02
constexpr uint32_t CORTEX_M7_CYCLE_TIME_US = 20000;   // 50Hz update rate
constexpr uint32_t CORTEX_M7_MAX_LATENCY_US = 40000;  // Total loop delay
constexpr uint32_t CORTEX_M7_INT_LATENCY_US = 5;      // Interrupt response
constexpr uint32_t CORTEX_M7_DMA_LATENCY_US = 2;      // DMA transfer latency

// HOLT HI-3593 GPIO Pin Assignments for Cortex-M7 Platform
struct HI3593_CortexM7_GPIO {
    static constexpr GPIOPort SPI_PORT = GPIOPort::PORT_A;
    static constexpr uint8_t SPI_SCK_PIN = 5;     // PA5: SPI1_SCK
    static constexpr uint8_t SPI_MISO_PIN = 6;    // PA6: SPI1_MISO
    static constexpr uint8_t SPI_MOSI_PIN = 7;    // PA7: SPI1_MOSI

    static constexpr GPIOPort CS_PORT = GPIOPort::PORT_A;
    static constexpr uint8_t CS_PIN = 4;          // PA4: Chip Select

    static constexpr GPIOPort CTRL_PORT = GPIOPort::PORT_B;
    static constexpr uint8_t RESET_PIN = 0;       // PB0: Reset
    static constexpr uint8_t ENABLE_PIN = 1;      // PB1: Enable
    static constexpr uint8_t TX_ENABLE_PIN = 2;   // PB2: TX Enable
    static constexpr uint8_t RX_ENABLE_PIN = 3;   // PB3: RX Enable

    static constexpr GPIOPort INT_PORT = GPIOPort::PORT_C;
    static constexpr uint8_t INT_PIN = 0;         // PC0: Combined Interrupt
    static constexpr uint8_t TX_INT_PIN = 1;      // PC1: TX Interrupt
    static constexpr uint8_t RX1_INT_PIN = 2;     // PC2: RX1 Interrupt
    static constexpr uint8_t RX2_INT_PIN = 3;     // PC3: RX2 Interrupt

    static constexpr GPIOPort STATUS_PORT = GPIOPort::PORT_D;
    static constexpr uint8_t TX_READY_PIN = 0;    // PD0: TX Ready
    static constexpr uint8_t RX1_READY_PIN = 1;   // PD1: RX1 Data Ready
    static constexpr uint8_t RX2_READY_PIN = 2;   // PD2: RX2 Data Ready
    static constexpr uint8_t ERROR_PIN = 3;       // PD3: Error Status
};

// HOLT HI-3598 GPIO Pin Assignments for Cortex-M7 Platform
struct HI3598_CortexM7_GPIO {
    static constexpr GPIOPort SPI_PORT = GPIOPort::PORT_B;
    static constexpr uint8_t SPI_SCK_PIN = 3;     // PB3: SPI3_SCK
    static constexpr uint8_t SPI_MISO_PIN = 4;    // PB4: SPI3_MISO
    static constexpr uint8_t SPI_MOSI_PIN = 5;    // PB5: SPI3_MOSI

    static constexpr GPIOPort CS_PORT = GPIOPort::PORT_A;
    static constexpr uint8_t CS_PIN = 15;         // PA15: Chip Select

    static constexpr GPIOPort CTRL_PORT = GPIOPort::PORT_C;
    static constexpr uint8_t RESET_PIN = 4;       // PC4: Reset
    static constexpr uint8_t ENABLE_PIN = 5;      // PC5: Enable

    // Channel select for 8-channel receiver
    static constexpr GPIOPort CH_SEL_PORT = GPIOPort::PORT_E;
    static constexpr uint8_t CH_SEL0_PIN = 0;     // PE0: Channel Select 0
    static constexpr uint8_t CH_SEL1_PIN = 1;     // PE1: Channel Select 1
    static constexpr uint8_t CH_SEL2_PIN = 2;     // PE2: Channel Select 2

    static constexpr GPIOPort INT_PORT = GPIOPort::PORT_D;
    static constexpr uint8_t INT_PIN = 4;         // PD4: Combined Interrupt
    static constexpr uint8_t DATA_READY_PIN = 5;  // PD5: Data Ready

    // Per-channel interrupt lines
    static constexpr GPIOPort CH_INT_PORT = GPIOPort::PORT_E;
    static constexpr std::array<uint8_t, 8> CH_INT_PINS = {8, 9, 10, 11, 12, 13, 14, 15};
};

// DDC BU-65170 GPIO Pin Assignments for Cortex-M7 Platform
struct BU65170_CortexM7_GPIO {
    // Parallel interface (memory-mapped via FMC)
    static constexpr GPIOPort DATA_PORT_LOW = GPIOPort::PORT_D;
    static constexpr GPIOPort DATA_PORT_HIGH = GPIOPort::PORT_E;

    static constexpr GPIOPort ADDR_PORT = GPIOPort::PORT_F;
    static constexpr uint8_t ADDR_START_PIN = 0;  // PF0-PF5: Address bits

    static constexpr GPIOPort CTRL_PORT = GPIOPort::PORT_G;
    static constexpr uint8_t RD_PIN = 0;          // PG0: Read strobe
    static constexpr uint8_t WR_PIN = 1;          // PG1: Write strobe
    static constexpr uint8_t CS_PIN = 2;          // PG2: Chip Select
    static constexpr uint8_t RESET_PIN = 3;       // PG3: Reset
    static constexpr uint8_t INT_PIN = 4;         // PG4: Interrupt

    static constexpr GPIOPort DMA_PORT = GPIOPort::PORT_H;
    static constexpr uint8_t DMA_REQ_PIN = 0;     // PH0: DMA Request
    static constexpr uint8_t DMA_ACK_PIN = 1;     // PH1: DMA Acknowledge
};

} // namespace cortex_m7

// ============================================================================
// PowerPC e500 Platform Configuration for ARINC 429
// Target: NXP QorIQ P2020, MPC8548, or similar avionics-grade PowerPC
// ============================================================================

namespace powerpc {

// PowerPC GPIO Base Addresses (MPC8548/P2020 compatible)
constexpr uintptr_t GPIO_BASE_ADDR = 0xE0000000;
constexpr uintptr_t GPIO1_BASE = GPIO_BASE_ADDR + 0x0FC00;
constexpr uintptr_t GPIO2_BASE = GPIO_BASE_ADDR + 0x0FD00;

// PowerPC GPIO Register Offsets
constexpr uint32_t GPIO_GPDIR_OFFSET = 0x00;   // GPIO Direction Register
constexpr uint32_t GPIO_GPODR_OFFSET = 0x04;   // GPIO Open Drain Register
constexpr uint32_t GPIO_GPDAT_OFFSET = 0x08;   // GPIO Data Register
constexpr uint32_t GPIO_GPIER_OFFSET = 0x0C;   // GPIO Interrupt Event Register
constexpr uint32_t GPIO_GPIMR_OFFSET = 0x10;   // GPIO Interrupt Mask Register
constexpr uint32_t GPIO_GPICR_OFFSET = 0x14;   // GPIO Interrupt Control Register

// MPIC (Multi-Processor Interrupt Controller) Configuration
constexpr uintptr_t MPIC_BASE = 0xE0040000;
constexpr uint32_t MPIC_GCR_OFFSET = 0x1020;   // Global Configuration Register
constexpr uint32_t MPIC_SVR_OFFSET = 0x1080;   // Spurious Vector Register
constexpr uint32_t MPIC_TFRR_OFFSET = 0x10F0;  // Timer Frequency Reporting Register
constexpr uint32_t MPIC_IPIVPR_OFFSET = 0x10A0; // IPI Vector/Priority
constexpr uint32_t MPIC_EIVPR_BASE = 0x50000;  // External Interrupt Vector/Priority
constexpr uint32_t MPIC_EIDR_BASE = 0x50010;   // External Interrupt Destination

// External Interrupt Numbers for ARINC 429
constexpr uint32_t ARINC429_IRQ_BASE = 0;      // External interrupt 0
constexpr uint32_t ARINC429_IRQ_COUNT = 8;

// eLBC (Enhanced Local Bus Controller) for memory-mapped transceivers
constexpr uintptr_t ELBC_BASE = 0xE0005000;
constexpr uint32_t ELBC_BR_BASE = 0x00;        // Base Registers
constexpr uint32_t ELBC_OR_BASE = 0x08;        // Option Registers
constexpr uint32_t ELBC_LBCR = 0xD0;           // LBC Configuration Register
constexpr uint32_t ELBC_LCRR = 0xD4;           // LBC Clock Ratio Register

// ARINC 429 Transceiver Memory-Mapped Addresses (via eLBC)
constexpr uintptr_t ARINC429_CH0_BASE = 0xF0000000;  // Chip Select 4
constexpr uintptr_t ARINC429_CH1_BASE = 0xF0100000;
constexpr uintptr_t ARINC429_CH2_BASE = 0xF0200000;
constexpr uintptr_t ARINC429_CH3_BASE = 0xF0300000;
constexpr uintptr_t ARINC429_CH4_BASE = 0xF1000000;  // Chip Select 5
constexpr uintptr_t ARINC429_CH5_BASE = 0xF1100000;
constexpr uintptr_t ARINC429_CH6_BASE = 0xF1200000;
constexpr uintptr_t ARINC429_CH7_BASE = 0xF1300000;

// SPI Configuration for ARINC 429 transceivers (eSPI controller)
constexpr uintptr_t ESPI_BASE = 0xE000F000;
constexpr uint32_t ESPI_MODE_REG = 0x00;
constexpr uint32_t ESPI_EVENT_REG = 0x04;
constexpr uint32_t ESPI_MASK_REG = 0x08;
constexpr uint32_t ESPI_COM_REG = 0x0C;
constexpr uint32_t ESPI_TX_REG = 0x10;
constexpr uint32_t ESPI_RX_REG = 0x20;
constexpr uint32_t ESPI_CSMODE_REG = 0x30;

// Timing Requirements per PR-FCC-01, PR-FCC-02 (PowerPC optimized)
constexpr uint32_t POWERPC_CYCLE_TIME_US = 20000;   // 50Hz update rate
constexpr uint32_t POWERPC_MAX_LATENCY_US = 40000;  // Total loop delay
constexpr uint32_t POWERPC_INT_LATENCY_US = 3;      // Interrupt response
constexpr uint32_t POWERPC_DMA_LATENCY_US = 1;      // DMA transfer latency

// HOLT HI-3593 GPIO Pin Assignments for PowerPC Platform
struct HI3593_PowerPC_GPIO {
    // GPIO1 assignments
    static constexpr uint8_t RESET_PIN = 0;       // GPIO1[0]: Reset
    static constexpr uint8_t ENABLE_PIN = 1;      // GPIO1[1]: Enable
    static constexpr uint8_t CS_PIN = 2;          // GPIO1[2]: Chip Select
    static constexpr uint8_t TX_ENABLE_PIN = 3;   // GPIO1[3]: TX Enable
    static constexpr uint8_t RX_ENABLE_PIN = 4;   // GPIO1[4]: RX Enable

    // GPIO2 assignments for status
    static constexpr uint8_t INT_PIN = 0;         // GPIO2[0]: Combined Interrupt
    static constexpr uint8_t TX_READY_PIN = 1;    // GPIO2[1]: TX Ready
    static constexpr uint8_t RX1_READY_PIN = 2;   // GPIO2[2]: RX1 Data Ready
    static constexpr uint8_t RX2_READY_PIN = 3;   // GPIO2[3]: RX2 Data Ready
    static constexpr uint8_t ERROR_PIN = 4;       // GPIO2[4]: Error Status
};

// HOLT HI-3598 GPIO Pin Assignments for PowerPC Platform
struct HI3598_PowerPC_GPIO {
    static constexpr uint8_t RESET_PIN = 5;       // GPIO1[5]: Reset
    static constexpr uint8_t ENABLE_PIN = 6;      // GPIO1[6]: Enable
    static constexpr uint8_t CS_PIN = 7;          // GPIO1[7]: Chip Select

    // Channel select
    static constexpr uint8_t CH_SEL0_PIN = 8;     // GPIO1[8]: Channel Select 0
    static constexpr uint8_t CH_SEL1_PIN = 9;     // GPIO1[9]: Channel Select 1
    static constexpr uint8_t CH_SEL2_PIN = 10;    // GPIO1[10]: Channel Select 2

    // Interrupts
    static constexpr uint8_t INT_PIN = 5;         // GPIO2[5]: Combined Interrupt
    static constexpr uint8_t DATA_READY_PIN = 6;  // GPIO2[6]: Data Ready
};

// DDC BU-65170 GPIO Pin Assignments for PowerPC Platform
struct BU65170_PowerPC_GPIO {
    // Control signals on GPIO1
    static constexpr uint8_t RESET_PIN = 11;      // GPIO1[11]: Reset
    static constexpr uint8_t CS_PIN = 12;         // GPIO1[12]: Chip Select
    static constexpr uint8_t INT_PIN = 7;         // GPIO2[7]: Interrupt

    // DMA interface
    static constexpr uint8_t DMA_REQ_PIN = 13;    // GPIO1[13]: DMA Request
    static constexpr uint8_t DMA_ACK_PIN = 14;    // GPIO1[14]: DMA Acknowledge
};

} // namespace powerpc

// ============================================================================
// Common Transceiver Initialization Sequences
// DO-254 Level A/B compliant power-on and reset sequences
// ============================================================================

namespace init_sequences {

// HOLT HI-3593 Initialization Timing Constants
namespace hi3593 {
    constexpr uint32_t POWER_UP_DELAY_US = 5000;      // VCC to operation
    constexpr uint32_t RESET_PULSE_WIDTH_US = 100;    // Reset pulse minimum
    constexpr uint32_t RESET_RECOVERY_US = 1000;      // Recovery after reset
    constexpr uint32_t CLOCK_STABLE_US = 500;         // Clock stabilization
    constexpr uint32_t REGISTER_ACCESS_DELAY_US = 1;  // Between register operations
    constexpr uint32_t LOOPBACK_TEST_TIMEOUT_US = 10000; // Self-test timeout
}

// HOLT HI-3598 Initialization Timing Constants
namespace hi3598 {
    constexpr uint32_t POWER_UP_DELAY_US = 3000;
    constexpr uint32_t RESET_PULSE_WIDTH_US = 50;
    constexpr uint32_t RESET_RECOVERY_US = 500;
    constexpr uint32_t CLOCK_STABLE_US = 200;
    constexpr uint32_t CHANNEL_SWITCH_US = 10;        // Channel selection time
    constexpr uint32_t REGISTER_ACCESS_DELAY_US = 1;
}

// DDC BU-65170 Initialization Timing Constants
namespace bu65170 {
    constexpr uint32_t POWER_UP_DELAY_US = 10000;     // Full initialization
    constexpr uint32_t RESET_PULSE_WIDTH_US = 200;
    constexpr uint32_t RESET_RECOVERY_US = 2000;
    constexpr uint32_t CLOCK_STABLE_US = 1000;
    constexpr uint32_t DMA_SETUP_US = 500;            // DMA configuration
    constexpr uint32_t REGISTER_ACCESS_DELAY_US = 2;
    constexpr uint32_t EXHAUSTIVE_BIT_TIMEOUT_US = 100000; // Full BIT
}

} // namespace init_sequences

// ============================================================================
// Interrupt Controller Configuration Structures
// ============================================================================

// Cortex-M7 NVIC Configuration for ARINC 429
struct CortexM7_NVIC_Config {
    uint32_t irq_number;
    uint8_t priority;             // 0-255, lower = higher priority
    uint8_t preempt_priority;     // Group priority (depends on PRIGROUP)
    uint8_t sub_priority;         // Sub-priority within group
    bool enable_on_init;

    // Priority grouping configuration
    static constexpr uint32_t PRIORITY_GROUP_4 = 0x03;  // 4 bits preempt, 0 bits sub
    static constexpr uint32_t PRIORITY_GROUP_3 = 0x04;  // 3 bits preempt, 1 bit sub
    static constexpr uint32_t PRIORITY_GROUP_2 = 0x05;  // 2 bits preempt, 2 bits sub
};

// PowerPC MPIC Configuration for ARINC 429
struct PowerPC_MPIC_Config {
    uint32_t vector_number;
    uint32_t priority;            // 0-15, higher = higher priority
    uint32_t destination_cpu;     // CPU mask for multi-core
    bool sense_level;             // true = level, false = edge
    bool polarity_low;            // true = active low, false = active high
    bool enable_on_init;

    // MPIC priority levels for avionics per PR-FCC-01
    static constexpr uint32_t PRIORITY_CRITICAL = 15;
    static constexpr uint32_t PRIORITY_HIGH = 12;
    static constexpr uint32_t PRIORITY_MEDIUM = 8;
    static constexpr uint32_t PRIORITY_LOW = 4;
};

// ============================================================================
// DO-254 Compliance Documentation Structures
// ============================================================================

struct DO254_ComplianceInfo {
    std::string design_assurance_level;    // "A", "B", "C", "D"
    std::string hardware_item_type;        // "PLD", "ASIC", "COTS", "Custom"
    std::string certification_basis;       // "14 CFR 25.1309", etc.
    std::string hardware_design_lifecycle; // DO-254 lifecycle data
    bool pbit_implemented;                 // Power-on Built-In Test
    bool cbit_implemented;                 // Continuous Built-In Test
    bool ibit_implemented;                 // Initiated Built-In Test
    bool mbit_implemented;                 // Maintenance Built-In Test
    float safety_objective_probability;    // e.g., 1e-9 for CAT
    std::string fault_coverage_percent;    // Testability analysis result
};

// Hardware Design Data per DO-254 Section 11
struct HardwareDesignData {
    std::string part_number;
    std::string revision;
    std::string vendor;
    std::string errata_document;
    std::map<std::string, std::string> timing_specifications;
    std::map<std::string, std::string> electrical_specifications;
    std::map<std::string, std::string> environmental_specifications;
};

} // namespace platform
} // namespace hal
} // namespace autopilot
