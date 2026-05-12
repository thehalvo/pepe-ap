#pragma once

// ARINC 629 Production Hardware Drivers
// Supports: Honeywell HI-6130, DDC BU-65169
// DO-178C DAL B Compliant Implementation for Flight Control Systems
// Requirement References: IR-FCC-01, IR-FCC-05, IR-SIF-02, PR-FCC-01, PR-FCC-02

#include "hal_types.h"
#include "hal_base.h"
#include "arinc_hal_interface.h"
#include "../arinc_629_interface.h"
#include <cstdint>
#include <atomic>
#include <chrono>
#include <array>
#include <mutex>
#include <functional>
#include <queue>
#include <vector>

namespace autopilot {
namespace hal {

// Forward declarations
class DMAController;
class InterruptController;

// Honeywell HI-6130 Register Definitions
// Multi-protocol BC/RT/MT ARINC 629 terminal controller
// Suitable for FCC inter-channel communication (IR-FCC-05, SR-FCC-01)
namespace hi6130 {
    // Global Control Register Block (0x0000 - 0x00FF)
    constexpr uint32_t REG_MASTER_CONFIG         = 0x0000;
    constexpr uint32_t REG_MASTER_STATUS         = 0x0004;
    constexpr uint32_t REG_TIME_TAG_CONFIG       = 0x0008;
    constexpr uint32_t REG_TIME_TAG_COUNT        = 0x000C;
    constexpr uint32_t REG_INTERRUPT_ENABLE      = 0x0010;
    constexpr uint32_t REG_INTERRUPT_STATUS      = 0x0014;
    constexpr uint32_t REG_INTERRUPT_OUTPUT      = 0x0018;
    constexpr uint32_t REG_HARDWARE_PENDING      = 0x001C;
    constexpr uint32_t REG_SELF_TEST_CONTROL     = 0x0020;
    constexpr uint32_t REG_SELF_TEST_STATUS      = 0x0024;
    constexpr uint32_t REG_FIRMWARE_VERSION      = 0x0028;
    constexpr uint32_t REG_DEVICE_ID             = 0x002C;

    // Bus Controller (BC) Registers (0x0100 - 0x01FF)
    constexpr uint32_t REG_BC_CONFIG             = 0x0100;
    constexpr uint32_t REG_BC_STATUS             = 0x0104;
    constexpr uint32_t REG_BC_FRAME_TIME         = 0x0108;
    constexpr uint32_t REG_BC_MSG_POINTER        = 0x010C;
    constexpr uint32_t REG_BC_CONDITION_CODE     = 0x0110;
    constexpr uint32_t REG_BC_GENERAL_PURPOSE    = 0x0114;
    constexpr uint32_t REG_BC_TIME_TAG           = 0x0118;
    constexpr uint32_t REG_BC_FRAME_COUNT        = 0x011C;
    constexpr uint32_t REG_BC_MSG_COUNT          = 0x0120;
    constexpr uint32_t REG_BC_ERROR_COUNT        = 0x0124;
    constexpr uint32_t REG_BC_RETRY_CONFIG       = 0x0128;
    constexpr uint32_t REG_BC_GAP_TIME           = 0x012C;

    // Remote Terminal (RT) Registers (0x0200 - 0x02FF)
    constexpr uint32_t REG_RT_CONFIG             = 0x0200;
    constexpr uint32_t REG_RT_STATUS             = 0x0204;
    constexpr uint32_t REG_RT_COMMAND_WORD       = 0x0208;
    constexpr uint32_t REG_RT_STATUS_WORD        = 0x020C;
    constexpr uint32_t REG_RT_LAST_CMD           = 0x0210;
    constexpr uint32_t REG_RT_BROADCAST_ENABLE   = 0x0214;
    constexpr uint32_t REG_RT_MSG_INFO           = 0x0218;
    constexpr uint32_t REG_RT_BUSY_BIT           = 0x021C;
    constexpr uint32_t REG_RT_VECTOR_WORD        = 0x0220;
    constexpr uint32_t REG_RT_BIT_WORD           = 0x0224;
    constexpr uint32_t REG_RT_ALT_STATUS         = 0x0228;

    // Bus Monitor (MT) Registers (0x0300 - 0x03FF)
    constexpr uint32_t REG_MT_CONFIG             = 0x0300;
    constexpr uint32_t REG_MT_STATUS             = 0x0304;
    constexpr uint32_t REG_MT_TRIGGER_CONFIG     = 0x0308;
    constexpr uint32_t REG_MT_FILTER_ENABLE      = 0x030C;
    constexpr uint32_t REG_MT_STACK_POINTER      = 0x0310;
    constexpr uint32_t REG_MT_STACK_START        = 0x0314;
    constexpr uint32_t REG_MT_STACK_END          = 0x0318;
    constexpr uint32_t REG_MT_COMMAND_COUNT      = 0x031C;

    // ARINC 629 Specific Registers (0x0400 - 0x04FF)
    constexpr uint32_t REG_A629_CONFIG           = 0x0400;
    constexpr uint32_t REG_A629_STATUS           = 0x0404;
    constexpr uint32_t REG_A629_TERMINAL_ID      = 0x0408;
    constexpr uint32_t REG_A629_SYNC_GAP         = 0x040C;
    constexpr uint32_t REG_A629_TRANSMIT_GAP     = 0x0410;
    constexpr uint32_t REG_A629_BUS_CYCLE        = 0x0414;
    constexpr uint32_t REG_A629_COLLISION_COUNT  = 0x0418;
    constexpr uint32_t REG_A629_PRIORITY         = 0x041C;
    constexpr uint32_t REG_A629_PROTOCOL_MODE    = 0x0420;
    constexpr uint32_t REG_A629_WORDSTRING_LEN   = 0x0424;
    constexpr uint32_t REG_A629_LABEL_CONFIG     = 0x0428;

    // Transmit Message Buffer (0x0500 - 0x07FF)
    constexpr uint32_t REG_TX_MSG_BASE           = 0x0500;
    constexpr uint32_t TX_MSG_BUFFER_SIZE        = 0x0300;
    constexpr uint32_t TX_MSG_MAX_COUNT          = 64;
    constexpr uint32_t TX_MSG_ENTRY_SIZE         = 0x10;

    // Receive Message Buffer (0x0800 - 0x0BFF)
    constexpr uint32_t REG_RX_MSG_BASE           = 0x0800;
    constexpr uint32_t RX_MSG_BUFFER_SIZE        = 0x0400;
    constexpr uint32_t RX_MSG_MAX_COUNT          = 128;
    constexpr uint32_t RX_MSG_ENTRY_SIZE         = 0x10;

    // DMA Registers (0x0C00 - 0x0CFF)
    constexpr uint32_t REG_DMA_CONTROL           = 0x0C00;
    constexpr uint32_t REG_DMA_STATUS            = 0x0C04;
    constexpr uint32_t REG_DMA_TX_ADDR           = 0x0C08;
    constexpr uint32_t REG_DMA_TX_COUNT          = 0x0C0C;
    constexpr uint32_t REG_DMA_RX_ADDR           = 0x0C10;
    constexpr uint32_t REG_DMA_RX_COUNT          = 0x0C14;
    constexpr uint32_t REG_DMA_ERROR             = 0x0C18;

    // Master Config Bit Definitions
    constexpr uint32_t MCFG_MASTER_RESET         = (1 << 0);
    constexpr uint32_t MCFG_BC_ENABLE            = (1 << 1);
    constexpr uint32_t MCFG_RT_ENABLE            = (1 << 2);
    constexpr uint32_t MCFG_MT_ENABLE            = (1 << 3);
    constexpr uint32_t MCFG_A629_ENABLE          = (1 << 4);
    constexpr uint32_t MCFG_INT_ENABLE           = (1 << 5);
    constexpr uint32_t MCFG_DMA_ENABLE           = (1 << 6);
    constexpr uint32_t MCFG_TIME_TAG_ENABLE      = (1 << 7);
    constexpr uint32_t MCFG_SELF_TEST            = (1 << 8);
    constexpr uint32_t MCFG_LOOPBACK             = (1 << 9);
    constexpr uint32_t MCFG_ENHANCED_MODE        = (1 << 10);

    // Master Status Bit Definitions
    constexpr uint32_t MSTAT_READY               = (1 << 0);
    constexpr uint32_t MSTAT_BC_ACTIVE           = (1 << 1);
    constexpr uint32_t MSTAT_RT_ACTIVE           = (1 << 2);
    constexpr uint32_t MSTAT_MT_ACTIVE           = (1 << 3);
    constexpr uint32_t MSTAT_A629_ACTIVE         = (1 << 4);
    constexpr uint32_t MSTAT_SELF_TEST_PASS      = (1 << 5);
    constexpr uint32_t MSTAT_SELF_TEST_FAIL      = (1 << 6);
    constexpr uint32_t MSTAT_DMA_ERROR           = (1 << 7);
    constexpr uint32_t MSTAT_BUS_ERROR           = (1 << 8);

    // A629 Config Bit Definitions
    constexpr uint32_t A629CFG_BASIC_PROTOCOL    = (0 << 0);
    constexpr uint32_t A629CFG_COMBINED_PROTOCOL = (1 << 0);
    constexpr uint32_t A629CFG_PERIODIC_PROTOCOL = (2 << 0);
    constexpr uint32_t A629CFG_TX_ENABLE         = (1 << 4);
    constexpr uint32_t A629CFG_RX_ENABLE         = (1 << 5);
    constexpr uint32_t A629CFG_MONITOR_ENABLE    = (1 << 6);
    constexpr uint32_t A629CFG_CRC_ENABLE        = (1 << 7);
    constexpr uint32_t A629CFG_AUTO_SYNC         = (1 << 8);
    constexpr uint32_t A629CFG_COLLISION_AVOID   = (1 << 9);
    constexpr uint32_t A629CFG_PRIORITY_ENABLE   = (1 << 10);

    // A629 Status Bit Definitions
    constexpr uint32_t A629STAT_BUS_ACTIVE       = (1 << 0);
    constexpr uint32_t A629STAT_SYNC_VALID       = (1 << 1);
    constexpr uint32_t A629STAT_TX_READY         = (1 << 2);
    constexpr uint32_t A629STAT_RX_READY         = (1 << 3);
    constexpr uint32_t A629STAT_COLLISION        = (1 << 4);
    constexpr uint32_t A629STAT_CRC_ERROR        = (1 << 5);
    constexpr uint32_t A629STAT_TIMEOUT          = (1 << 6);
    constexpr uint32_t A629STAT_OVERFLOW         = (1 << 7);
    constexpr uint32_t A629STAT_MSG_PENDING      = (1 << 8);

    // Interrupt Enable/Status Bit Definitions
    constexpr uint32_t INT_BC_COMPLETE           = (1 << 0);
    constexpr uint32_t INT_RT_MSG                = (1 << 1);
    constexpr uint32_t INT_MT_MSG                = (1 << 2);
    constexpr uint32_t INT_A629_TX_COMPLETE      = (1 << 3);
    constexpr uint32_t INT_A629_RX_READY         = (1 << 4);
    constexpr uint32_t INT_A629_COLLISION        = (1 << 5);
    constexpr uint32_t INT_A629_ERROR            = (1 << 6);
    constexpr uint32_t INT_DMA_COMPLETE          = (1 << 7);
    constexpr uint32_t INT_DMA_ERROR             = (1 << 8);
    constexpr uint32_t INT_SELF_TEST_DONE        = (1 << 9);
    constexpr uint32_t INT_TIME_TAG_ROLLOVER     = (1 << 10);

    // Timing constants
    constexpr uint32_t DEFAULT_SYNC_GAP_US       = 50;
    constexpr uint32_t DEFAULT_TRANSMIT_GAP_US   = 10;
    constexpr uint32_t DEFAULT_BUS_CYCLE_US      = 20000;
    constexpr uint32_t MAX_WORDSTRING_LENGTH     = 256;
    constexpr uint32_t SELF_TEST_TIMEOUT_MS      = 100;
}

// DDC BU-65169 Register Definitions
// High performance ARINC 629 bus controller with DMA
// Suitable for high throughput FCC applications (PR-FCC-01, PR-FCC-02)
namespace bu65169 {
    // Global Control Block (0x0000 - 0x00FF)
    constexpr uint32_t REG_GLOBAL_CONTROL        = 0x0000;
    constexpr uint32_t REG_GLOBAL_STATUS         = 0x0004;
    constexpr uint32_t REG_GLOBAL_RESET          = 0x0008;
    constexpr uint32_t REG_FIRMWARE_VERSION      = 0x000C;
    constexpr uint32_t REG_BOARD_ID              = 0x0010;
    constexpr uint32_t REG_SERIAL_NUMBER         = 0x0014;
    constexpr uint32_t REG_TEMPERATURE           = 0x0018;
    constexpr uint32_t REG_POWER_STATUS          = 0x001C;

    // Interrupt Control Block (0x0100 - 0x01FF)
    constexpr uint32_t REG_INT_ENABLE            = 0x0100;
    constexpr uint32_t REG_INT_STATUS            = 0x0104;
    constexpr uint32_t REG_INT_PENDING           = 0x0108;
    constexpr uint32_t REG_INT_CLEAR             = 0x010C;
    constexpr uint32_t REG_INT_EDGE_LEVEL        = 0x0110;
    constexpr uint32_t REG_INT_PRIORITY          = 0x0114;
    constexpr uint32_t REG_INT_VECTOR            = 0x0118;

    // ARINC 629 Channel A Registers (0x0200 - 0x02FF)
    constexpr uint32_t REG_CHA_CONFIG            = 0x0200;
    constexpr uint32_t REG_CHA_STATUS            = 0x0204;
    constexpr uint32_t REG_CHA_CONTROL           = 0x0208;
    constexpr uint32_t REG_CHA_TERMINAL_ID       = 0x020C;
    constexpr uint32_t REG_CHA_SYNC_CONFIG       = 0x0210;
    constexpr uint32_t REG_CHA_TIMING            = 0x0214;
    constexpr uint32_t REG_CHA_BUS_UTILIZATION   = 0x0218;
    constexpr uint32_t REG_CHA_ERROR_COUNT       = 0x021C;
    constexpr uint32_t REG_CHA_COLLISION_COUNT   = 0x0220;
    constexpr uint32_t REG_CHA_MSG_COUNT         = 0x0224;
    constexpr uint32_t REG_CHA_TIMESTAMP         = 0x0228;
    constexpr uint32_t REG_CHA_LAST_MSG_ID       = 0x022C;

    // ARINC 629 Channel B Registers (0x0300 - 0x03FF)
    constexpr uint32_t REG_CHB_CONFIG            = 0x0300;
    constexpr uint32_t REG_CHB_STATUS            = 0x0304;
    constexpr uint32_t REG_CHB_CONTROL           = 0x0308;
    constexpr uint32_t REG_CHB_TERMINAL_ID       = 0x030C;
    constexpr uint32_t REG_CHB_SYNC_CONFIG       = 0x0310;
    constexpr uint32_t REG_CHB_TIMING            = 0x0314;
    constexpr uint32_t REG_CHB_BUS_UTILIZATION   = 0x0318;
    constexpr uint32_t REG_CHB_ERROR_COUNT       = 0x031C;
    constexpr uint32_t REG_CHB_COLLISION_COUNT   = 0x0320;
    constexpr uint32_t REG_CHB_MSG_COUNT         = 0x0324;
    constexpr uint32_t REG_CHB_TIMESTAMP         = 0x0328;
    constexpr uint32_t REG_CHB_LAST_MSG_ID       = 0x032C;

    // Transmit Message Control (0x0400 - 0x04FF)
    constexpr uint32_t REG_TX_CONTROL            = 0x0400;
    constexpr uint32_t REG_TX_STATUS             = 0x0404;
    constexpr uint32_t REG_TX_MSG_POINTER        = 0x0408;
    constexpr uint32_t REG_TX_MSG_COUNT          = 0x040C;
    constexpr uint32_t REG_TX_FIFO_STATUS        = 0x0410;
    constexpr uint32_t REG_TX_SCHEDULE_BASE      = 0x0420;
    constexpr uint32_t TX_SCHEDULE_ENTRIES       = 32;
    constexpr uint32_t TX_SCHEDULE_ENTRY_SIZE    = 8;

    // Receive Message Control (0x0500 - 0x05FF)
    constexpr uint32_t REG_RX_CONTROL            = 0x0500;
    constexpr uint32_t REG_RX_STATUS             = 0x0504;
    constexpr uint32_t REG_RX_MSG_POINTER        = 0x0508;
    constexpr uint32_t REG_RX_MSG_COUNT          = 0x050C;
    constexpr uint32_t REG_RX_FIFO_STATUS        = 0x0510;
    constexpr uint32_t REG_RX_FILTER_BASE        = 0x0520;
    constexpr uint32_t RX_FILTER_ENTRIES         = 64;
    constexpr uint32_t RX_FILTER_ENTRY_SIZE      = 4;

    // DMA Control Block (0x0600 - 0x06FF)
    constexpr uint32_t REG_DMA_GLOBAL_CTRL       = 0x0600;
    constexpr uint32_t REG_DMA_GLOBAL_STATUS     = 0x0604;
    constexpr uint32_t REG_DMA_TX_BASE_ADDR      = 0x0608;
    constexpr uint32_t REG_DMA_TX_COUNT          = 0x060C;
    constexpr uint32_t REG_DMA_TX_CURRENT        = 0x0610;
    constexpr uint32_t REG_DMA_RX_BASE_ADDR      = 0x0618;
    constexpr uint32_t REG_DMA_RX_COUNT          = 0x061C;
    constexpr uint32_t REG_DMA_RX_CURRENT        = 0x0620;
    constexpr uint32_t REG_DMA_ERROR_ADDR        = 0x0628;
    constexpr uint32_t REG_DMA_ERROR_INFO        = 0x062C;

    // Message Buffer Memory (0x1000 - 0x1FFF)
    constexpr uint32_t REG_MSG_BUFFER_BASE       = 0x1000;
    constexpr uint32_t MSG_BUFFER_SIZE           = 0x1000;
    constexpr uint32_t MAX_MSG_SIZE              = 264;
    constexpr uint32_t TX_MSG_BUFFER_OFFSET      = 0x0000;
    constexpr uint32_t RX_MSG_BUFFER_OFFSET      = 0x0800;

    // Built-in Test Block (0x0700 - 0x07FF)
    constexpr uint32_t REG_BIT_CONTROL           = 0x0700;
    constexpr uint32_t REG_BIT_STATUS            = 0x0704;
    constexpr uint32_t REG_BIT_ERROR_COUNT       = 0x0708;
    constexpr uint32_t REG_BIT_LOOPBACK          = 0x070C;
    constexpr uint32_t REG_BIT_PATTERN_TX        = 0x0710;
    constexpr uint32_t REG_BIT_PATTERN_RX        = 0x0714;
    constexpr uint32_t REG_BIT_CRC_RESULT        = 0x0718;
    constexpr uint32_t REG_BIT_TIMING_RESULT     = 0x071C;

    // Global Control Bit Definitions
    constexpr uint32_t GCTRL_MASTER_RESET        = (1 << 0);
    constexpr uint32_t GCTRL_CHA_ENABLE          = (1 << 1);
    constexpr uint32_t GCTRL_CHB_ENABLE          = (1 << 2);
    constexpr uint32_t GCTRL_INT_ENABLE          = (1 << 3);
    constexpr uint32_t GCTRL_DMA_ENABLE          = (1 << 4);
    constexpr uint32_t GCTRL_TIMESTAMP_ENABLE    = (1 << 5);
    constexpr uint32_t GCTRL_SELF_TEST           = (1 << 6);
    constexpr uint32_t GCTRL_LOOPBACK_A          = (1 << 7);
    constexpr uint32_t GCTRL_LOOPBACK_B          = (1 << 8);
    constexpr uint32_t GCTRL_REDUNDANCY_MODE     = (1 << 9);

    // Channel Config Bit Definitions
    constexpr uint32_t CHCFG_BASIC_PROTOCOL      = (0 << 0);
    constexpr uint32_t CHCFG_COMBINED_PROTOCOL   = (1 << 0);
    constexpr uint32_t CHCFG_PERIODIC_PROTOCOL   = (2 << 0);
    constexpr uint32_t CHCFG_TX_ENABLE           = (1 << 4);
    constexpr uint32_t CHCFG_RX_ENABLE           = (1 << 5);
    constexpr uint32_t CHCFG_MONITOR_ENABLE      = (1 << 6);
    constexpr uint32_t CHCFG_CRC_CHECK           = (1 << 7);
    constexpr uint32_t CHCFG_CRC_GENERATE        = (1 << 8);
    constexpr uint32_t CHCFG_AUTO_SYNC           = (1 << 9);
    constexpr uint32_t CHCFG_COLLISION_DETECT    = (1 << 10);
    constexpr uint32_t CHCFG_PRIORITY_ARBITER    = (1 << 11);

    // Channel Status Bit Definitions
    constexpr uint32_t CHSTAT_BUS_ACTIVE         = (1 << 0);
    constexpr uint32_t CHSTAT_SYNC_VALID         = (1 << 1);
    constexpr uint32_t CHSTAT_TX_ACTIVE          = (1 << 2);
    constexpr uint32_t CHSTAT_TX_READY           = (1 << 3);
    constexpr uint32_t CHSTAT_RX_ACTIVE          = (1 << 4);
    constexpr uint32_t CHSTAT_RX_READY           = (1 << 5);
    constexpr uint32_t CHSTAT_MSG_PENDING        = (1 << 6);
    constexpr uint32_t CHSTAT_COLLISION          = (1 << 7);
    constexpr uint32_t CHSTAT_CRC_ERROR          = (1 << 8);
    constexpr uint32_t CHSTAT_TIMEOUT            = (1 << 9);
    constexpr uint32_t CHSTAT_FIFO_OVERFLOW      = (1 << 10);
    constexpr uint32_t CHSTAT_FIFO_UNDERFLOW     = (1 << 11);

    // TX Control Bit Definitions
    constexpr uint32_t TXCTRL_ENABLE             = (1 << 0);
    constexpr uint32_t TXCTRL_DMA_MODE           = (1 << 1);
    constexpr uint32_t TXCTRL_SCHEDULED          = (1 << 2);
    constexpr uint32_t TXCTRL_IMMEDIATE          = (1 << 3);
    constexpr uint32_t TXCTRL_FIFO_CLEAR         = (1 << 4);
    constexpr uint32_t TXCTRL_CRC_APPEND         = (1 << 5);

    // RX Control Bit Definitions
    constexpr uint32_t RXCTRL_ENABLE             = (1 << 0);
    constexpr uint32_t RXCTRL_DMA_MODE           = (1 << 1);
    constexpr uint32_t RXCTRL_FILTER_ENABLE      = (1 << 2);
    constexpr uint32_t RXCTRL_FIFO_CLEAR         = (1 << 3);
    constexpr uint32_t RXCTRL_CRC_CHECK          = (1 << 4);
    constexpr uint32_t RXCTRL_TIMESTAMP          = (1 << 5);

    // FIFO Status Bit Definitions
    constexpr uint32_t FIFO_EMPTY                = (1 << 0);
    constexpr uint32_t FIFO_FULL                 = (1 << 1);
    constexpr uint32_t FIFO_HALF                 = (1 << 2);
    constexpr uint32_t FIFO_OVERFLOW             = (1 << 3);
    constexpr uint32_t FIFO_UNDERFLOW            = (1 << 4);
    constexpr uint32_t FIFO_COUNT_MASK           = 0xFFFF0000;
    constexpr uint32_t FIFO_COUNT_SHIFT          = 16;

    // Interrupt Bit Definitions
    constexpr uint32_t INT_CHA_TX_COMPLETE       = (1 << 0);
    constexpr uint32_t INT_CHA_RX_READY          = (1 << 1);
    constexpr uint32_t INT_CHA_COLLISION         = (1 << 2);
    constexpr uint32_t INT_CHA_ERROR             = (1 << 3);
    constexpr uint32_t INT_CHB_TX_COMPLETE       = (1 << 4);
    constexpr uint32_t INT_CHB_RX_READY          = (1 << 5);
    constexpr uint32_t INT_CHB_COLLISION         = (1 << 6);
    constexpr uint32_t INT_CHB_ERROR             = (1 << 7);
    constexpr uint32_t INT_DMA_COMPLETE          = (1 << 8);
    constexpr uint32_t INT_DMA_ERROR             = (1 << 9);
    constexpr uint32_t INT_SELF_TEST_DONE        = (1 << 10);
    constexpr uint32_t INT_WATCHDOG              = (1 << 11);

    // BIT Control Bit Definitions
    constexpr uint32_t BIT_START                 = (1 << 0);
    constexpr uint32_t BIT_LOOPBACK_INT          = (1 << 1);
    constexpr uint32_t BIT_LOOPBACK_EXT          = (1 << 2);
    constexpr uint32_t BIT_PATTERN_TEST          = (1 << 3);
    constexpr uint32_t BIT_CRC_TEST              = (1 << 4);
    constexpr uint32_t BIT_TIMING_TEST           = (1 << 5);
    constexpr uint32_t BIT_MEMORY_TEST           = (1 << 6);
    constexpr uint32_t BIT_DMA_TEST              = (1 << 7);

    // BIT Status Bit Definitions
    constexpr uint32_t BITSTAT_COMPLETE          = (1 << 0);
    constexpr uint32_t BITSTAT_PASS              = (1 << 1);
    constexpr uint32_t BITSTAT_FAIL              = (1 << 2);
    constexpr uint32_t BITSTAT_LOOPBACK_PASS     = (1 << 3);
    constexpr uint32_t BITSTAT_PATTERN_PASS      = (1 << 4);
    constexpr uint32_t BITSTAT_CRC_PASS          = (1 << 5);
    constexpr uint32_t BITSTAT_TIMING_PASS       = (1 << 6);
    constexpr uint32_t BITSTAT_MEMORY_PASS       = (1 << 7);
    constexpr uint32_t BITSTAT_DMA_PASS          = (1 << 8);

    // Timing constants
    constexpr uint32_t TX_FIFO_DEPTH             = 64;
    constexpr uint32_t RX_FIFO_DEPTH             = 128;
    constexpr uint32_t MAX_TERMINALS             = 120;
    constexpr uint32_t MIN_SYNC_GAP_US           = 50;
    constexpr uint32_t MIN_MSG_GAP_US            = 10;
    constexpr uint32_t SELF_TEST_TIMEOUT_MS      = 200;
}

// Diagnostic and monitoring data structure for DO-178C compliance reporting
struct ARINC629DiagnosticData {
    uint64_t total_messages_transmitted;
    uint64_t total_messages_received;
    uint64_t crc_errors;
    uint64_t collision_errors;
    uint64_t timeout_errors;
    uint64_t overflow_errors;
    uint64_t sequence_errors;
    uint64_t dma_errors;
    uint64_t bit_failures;
    float bus_utilization_percent;
    float signal_quality_percent;
    uint32_t active_terminal_count;
    std::chrono::steady_clock::time_point last_transmission;
    std::chrono::steady_clock::time_point last_reception;
    std::chrono::steady_clock::time_point last_bit_test;
    bool bit_test_passed;
    bool sync_valid;
    bool bus_healthy;

    void reset() {
        total_messages_transmitted = 0;
        total_messages_received = 0;
        crc_errors = 0;
        collision_errors = 0;
        timeout_errors = 0;
        overflow_errors = 0;
        sequence_errors = 0;
        dma_errors = 0;
        bit_failures = 0;
        bus_utilization_percent = 0.0f;
        signal_quality_percent = 100.0f;
        active_terminal_count = 0;
        bit_test_passed = false;
        sync_valid = false;
        bus_healthy = false;
    }
};

// ARINC 629 schedule entry for periodic transmission
struct ARINC629HWScheduleEntry {
    uint16_t message_id;
    uint8_t priority;
    uint32_t period_us;
    uint32_t offset_us;
    bool enabled;
    uintptr_t buffer_address;
    uint16_t buffer_length;
};

// Interrupt callback type for asynchronous operation
using ARINC629InterruptCallback = std::function<void(uint32_t channel, uint32_t status)>;

// Message received callback type
using ARINC629MessageCallback = std::function<void(const avionics::ARINC629Message& message)>;

// Honeywell HI-6130 Hardware Driver
// Multi-protocol BC/RT/MT terminal controller
// Suitable for FCC inter-channel communication (IR-FCC-05, SR-FCC-01)
class HoneywellHI6130Driver : public ARINC629HAL {
public:
    explicit HoneywellHI6130Driver(uintptr_t base_address);
    ~HoneywellHI6130Driver() override;

    HoneywellHI6130Driver(const HoneywellHI6130Driver&) = delete;
    HoneywellHI6130Driver& operator=(const HoneywellHI6130Driver&) = delete;

    // ARINC629HAL interface implementation
    HALResult initialize(const HardwareConfig& config) override;
    HALResult shutdown() override;
    HALResult reset() override;

    HALResult configure_controller(const HardwareConfig& config) override;
    BusStatus get_bus_status() const override;

    HALResult start_transmission() override;
    HALResult stop_transmission() override;
    HALResult synchronize_bus() override;

    HALResult transmit_message(const avionics::ARINC629Message& message) override;
    HALResult receive_message(avionics::ARINC629Message& message) override;
    bool is_message_available() const override;

    HALResult configure_schedule(const std::vector<avionics::ARINC629Schedule>& schedules) override;
    HALResult enable_periodic_transmission() override;
    HALResult disable_periodic_transmission() override;

    HALResult perform_bus_test() override;
    HALResult measure_bus_loading() override;
    HALResult detect_bus_anomalies() override;

    // Extended functionality for production use
    HALResult set_terminal_id(uint8_t terminal_id);
    HALResult get_terminal_id(uint8_t& terminal_id) const;
    HALResult set_protocol_mode(HardwareConfig::BusMode mode);
    HALResult configure_timing(uint32_t sync_gap_us, uint32_t transmit_gap_us, uint32_t bus_cycle_us);
    HALResult enable_interrupts(uint32_t mask, ARINC629InterruptCallback callback);
    HALResult disable_interrupts();
    HALResult register_message_callback(ARINC629MessageCallback callback);

    HALResult enable_dma_mode(uintptr_t tx_buffer, uint32_t tx_size,
                             uintptr_t rx_buffer, uint32_t rx_size);
    HALResult disable_dma_mode();

    HALResult configure_collision_avoidance(bool enable, uint8_t priority);
    HALResult get_collision_count(uint32_t& count) const;

    ARINC629DiagnosticData get_diagnostics() const;
    HALResult clear_error_counters();
    HALResult get_firmware_version(uint32_t& version) const;
    HALResult get_device_id(uint32_t& device_id) const;

    HALResult perform_loopback_test();
    HALResult perform_exhaustive_bit_test();

private:
    uintptr_t base_address_;
    HardwareConfig config_;
    mutable std::mutex mutex_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> tx_enabled_{false};
    std::atomic<bool> rx_enabled_{false};
    std::atomic<bool> periodic_tx_enabled_{false};
    std::atomic<bool> loopback_enabled_{false};
    std::atomic<bool> dma_enabled_{false};

    uint8_t terminal_id_{1};
    HardwareConfig::BusMode protocol_mode_{HardwareConfig::BusMode::BASIC_PROTOCOL};

    // Message buffers
    std::queue<avionics::ARINC629Message> rx_queue_;
    static constexpr size_t MAX_RX_QUEUE_SIZE = 256;

    // Schedule entries
    std::vector<ARINC629HWScheduleEntry> schedule_entries_;

    // Diagnostics tracking
    mutable ARINC629DiagnosticData diagnostics_;

    // Interrupt and callback handling
    ARINC629InterruptCallback interrupt_callback_;
    ARINC629MessageCallback message_callback_;

    // Internal methods
    void write_register(uint32_t offset, uint32_t value);
    uint32_t read_register(uint32_t offset) const;
    HALResult wait_for_tx_ready(std::chrono::microseconds timeout);
    HALResult wait_for_rx_data(std::chrono::microseconds timeout);
    void update_diagnostics_on_error(uint32_t status);
    HALResult configure_message_buffer(bool is_tx, uint32_t index,
                                       const avionics::ARINC629Message& message);
    HALResult read_message_from_buffer(uint32_t index, avionics::ARINC629Message& message);
    void process_received_messages();
    HALResult apply_schedule_to_hardware();
    uint32_t calculate_crc32(const uint8_t* data, size_t length) const;
};

// DDC BU-65169 Hardware Driver
// High performance dual channel ARINC 629 controller with DMA
// Suitable for high throughput FCC applications (PR-FCC-01, PR-FCC-02)
class DDCBU65169Driver : public ARINC629HAL {
public:
    explicit DDCBU65169Driver(uintptr_t base_address);
    ~DDCBU65169Driver() override;

    DDCBU65169Driver(const DDCBU65169Driver&) = delete;
    DDCBU65169Driver& operator=(const DDCBU65169Driver&) = delete;

    // ARINC629HAL interface implementation
    HALResult initialize(const HardwareConfig& config) override;
    HALResult shutdown() override;
    HALResult reset() override;

    HALResult configure_controller(const HardwareConfig& config) override;
    BusStatus get_bus_status() const override;

    HALResult start_transmission() override;
    HALResult stop_transmission() override;
    HALResult synchronize_bus() override;

    HALResult transmit_message(const avionics::ARINC629Message& message) override;
    HALResult receive_message(avionics::ARINC629Message& message) override;
    bool is_message_available() const override;

    HALResult configure_schedule(const std::vector<avionics::ARINC629Schedule>& schedules) override;
    HALResult enable_periodic_transmission() override;
    HALResult disable_periodic_transmission() override;

    HALResult perform_bus_test() override;
    HALResult measure_bus_loading() override;
    HALResult detect_bus_anomalies() override;

    // Extended functionality for dual channel operation
    enum class Channel { A = 0, B = 1 };

    HALResult select_active_channel(Channel channel);
    HALResult get_active_channel(Channel& channel) const;
    HALResult enable_channel(Channel channel);
    HALResult disable_channel(Channel channel);
    HALResult get_channel_status(Channel channel, BusStatus& status) const;

    HALResult transmit_message_on_channel(Channel channel, const avionics::ARINC629Message& message);
    HALResult receive_message_from_channel(Channel channel, avionics::ARINC629Message& message);
    bool is_message_available_on_channel(Channel channel) const;

    HALResult enable_redundancy_mode();
    HALResult disable_redundancy_mode();
    bool is_redundancy_mode_active() const;

    HALResult set_terminal_id(uint8_t terminal_id);
    HALResult get_terminal_id(uint8_t& terminal_id) const;
    HALResult set_protocol_mode(HardwareConfig::BusMode mode);

    HALResult enable_interrupts(uint32_t mask, ARINC629InterruptCallback callback);
    HALResult disable_interrupts();
    HALResult register_message_callback(ARINC629MessageCallback callback);

    HALResult configure_dma(Channel channel, bool is_tx,
                           uintptr_t buffer_address, uint32_t buffer_size);
    HALResult start_dma_transfer(Channel channel, bool is_tx);
    HALResult stop_dma_transfer(Channel channel, bool is_tx);
    HALResult get_dma_status(Channel channel, bool is_tx, uint32_t& transferred) const;

    HALResult configure_message_filter(uint16_t message_id, bool enable);
    HALResult clear_all_filters();

    HALResult configure_timing(uint32_t sync_gap_us, uint32_t msg_gap_us);
    HALResult get_bus_utilization(Channel channel, float& utilization) const;

    ARINC629DiagnosticData get_diagnostics() const;
    ARINC629DiagnosticData get_channel_diagnostics(Channel channel) const;
    HALResult clear_error_counters();

    HALResult get_firmware_version(uint32_t& version) const;
    HALResult get_board_id(uint32_t& board_id) const;
    HALResult get_serial_number(uint32_t& serial) const;
    HALResult get_temperature(float& celsius) const;

    HALResult perform_loopback_test(Channel channel);
    HALResult perform_exhaustive_bit_test();
    HALResult perform_pattern_test();
    HALResult perform_crc_test();

private:
    uintptr_t base_address_;
    HardwareConfig config_;
    mutable std::mutex mutex_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> cha_enabled_{false};
    std::atomic<bool> chb_enabled_{false};
    std::atomic<bool> redundancy_mode_{false};
    std::atomic<bool> dma_enabled_{false};
    Channel active_channel_{Channel::A};

    uint8_t terminal_id_{1};
    HardwareConfig::BusMode protocol_mode_{HardwareConfig::BusMode::BASIC_PROTOCOL};

    // Per-channel message queues
    std::queue<avionics::ARINC629Message> rx_queue_a_;
    std::queue<avionics::ARINC629Message> rx_queue_b_;
    static constexpr size_t MAX_RX_QUEUE_SIZE = 256;

    // Message filters
    std::array<bool, 65536> message_filters_;

    // Schedule entries
    std::vector<ARINC629HWScheduleEntry> schedule_entries_;

    // Per-channel diagnostics
    mutable ARINC629DiagnosticData diagnostics_a_;
    mutable ARINC629DiagnosticData diagnostics_b_;

    // Interrupt and callback handling
    ARINC629InterruptCallback interrupt_callback_;
    ARINC629MessageCallback message_callback_;

    // Internal methods
    void write_register(uint32_t offset, uint32_t value);
    uint32_t read_register(uint32_t offset) const;
    uint32_t get_channel_config_base(Channel channel) const;
    HALResult wait_for_tx_ready(Channel channel, std::chrono::microseconds timeout);
    HALResult wait_for_rx_data(Channel channel, std::chrono::microseconds timeout);
    void update_diagnostics_on_error(Channel channel, uint32_t status);
    HALResult write_message_to_fifo(Channel channel, const avionics::ARINC629Message& message);
    HALResult read_message_from_fifo(Channel channel, avionics::ARINC629Message& message);
    void process_received_messages(Channel channel);
    HALResult apply_schedule_to_hardware();
    uint32_t calculate_crc32(const uint8_t* data, size_t length) const;
    bool check_message_filter(uint16_t message_id) const;
};

// Production HAL Factory extension for ARINC 629 hardware driver selection
class ProductionARINC629HALFactory {
public:
    // Create appropriate hardware driver based on configuration
    static std::unique_ptr<ARINC629HAL> create_production_arinc629_hal(
        const ARINC629HAL::HardwareConfig& config);

    // Hardware detection and validation
    static bool detect_controller(uintptr_t base_address,
                                  ARINC629HAL::HardwareConfig::ControllerType& detected_type);
    static bool validate_hardware_configuration(const ARINC629HAL::HardwareConfig& config);

    // DO-178C compliance helpers
    static bool verify_hardware_integrity(const ARINC629HAL& hal);
    static void log_hardware_configuration(const ARINC629HAL::HardwareConfig& config);

    // Platform-specific initialization helpers
    static HALResult initialize_for_powerpc(ARINC629HAL& hal,
                                           const ARINC629HAL::HardwareConfig& config);
    static HALResult initialize_for_cortex_m7(ARINC629HAL& hal,
                                              const ARINC629HAL::HardwareConfig& config);
};

} // namespace hal
} // namespace autopilot
