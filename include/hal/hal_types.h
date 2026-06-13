#pragma once

#include <cstdint>
#include <string>
#include <chrono>
#include <functional>

namespace autopilot {
namespace hal {

enum class HALResult {
    SUCCESS = 0,
    ERROR_TIMEOUT = -1,
    ERROR_HARDWARE_FAULT = -2,
    ERROR_INVALID_PARAMETER = -3,
    ERROR_NOT_INITIALIZED = -4,
    ERROR_BUSY = -5,
    ERROR_NOT_SUPPORTED = -6,
    ERROR_COMMUNICATION = -7,
    ERROR_POWER_FAULT = -8,
    ERROR_ALREADY_INITIALIZED = -9,
    ERROR_SELF_TEST_FAILED = -10,
    ERROR_OVERTEMPERATURE = -11,
    ERROR_INVALID_MODE = -12,
    ERROR_NO_DATA = -13
};

enum class HALState {
    UNINITIALIZED,
    INITIALIZING,
    READY,
    ACTIVE,
    ERROR,
    FAULT,
    SHUTDOWN
};

enum class HardwarePlatform {
    SIMULATION,
    CORTEX_M7,
    POWERPC,
    X86_64,
    ARM_CORTEX_A,
    CUSTOM_ASIC
};

enum class BoardType {
    SIMULATION_BOARD,
    FCC_MAIN_BOARD_REV_A,
    FCC_MAIN_BOARD_REV_B,
    SENSOR_INTERFACE_BOARD,
    ACTUATOR_CONTROL_BOARD,
    COMMUNICATION_BOARD,
    AVIONICS_FCC,         // Collins Flight Control Computer
    AVIONICS_IMA,         // Integrated Modular Avionics
    CUSTOM_BOARD          // Custom avionics platform
};

enum class BusType {
    ARINC429,
    ARINC664,
    MIL_STD_1553,
    CAN_AEROSPACE,
    CAN_FD,             // CAN Flexible Data rate (ISO 11898 Part 1:2015)
    DISCRETE_IO,
    ANALOG,
    SPI,
    I2C,
    ETHERNET
};

enum class InterruptPriority {
    CRITICAL = 0,      
    HIGH = 1,
    MEDIUM = 2,
    LOW = 3,
    IDLE = 4
};

enum class DMAChannel {
    CHANNEL_0 = 0,
    CHANNEL_1 = 1,
    CHANNEL_2 = 2,
    CHANNEL_3 = 3,
    CHANNEL_4 = 4,
    CHANNEL_5 = 5,
    CHANNEL_6 = 6,
    CHANNEL_7 = 7
};

enum class TimerChannel {
    TIMER_0 = 0,
    TIMER_1 = 1,
    TIMER_2 = 2,
    TIMER_3 = 3,
    TIMER_4 = 4,
    TIMER_5 = 5
};

enum class HardwareType {
    SENSOR_INTERFACE,
    ACTUATOR_CONTROLLER,
    COMMUNICATION_INTERFACE,
    DISPLAY_CONTROLLER,
    POWER_MANAGEMENT,
    MEMORY_CONTROLLER,
    TIMING_CONTROLLER,
    GENERIC
};

enum class GPIOPin {
    PIN_0 = (1 << 0),
    PIN_1 = (1 << 1),
    PIN_2 = (1 << 2),
    PIN_3 = (1 << 3),
    PIN_4 = (1 << 4),
    PIN_5 = (1 << 5),
    PIN_6 = (1 << 6),
    PIN_7 = (1 << 7),
    PIN_8 = (1 << 8),
    PIN_9 = (1 << 9),
    PIN_10 = (1 << 10),
    PIN_11 = (1 << 11),
    PIN_12 = (1 << 12),
    PIN_13 = (1 << 13),
    PIN_14 = (1 << 14),
    PIN_15 = (1 << 15)
};

enum class GPIOMode {
    INPUT,
    OUTPUT,
    ALTERNATE_FUNCTION,
    ANALOG
};

enum class GPIOPull {
    NONE,
    PULL_UP,
    PULL_DOWN
};

struct HardwareVersion {
    uint8_t major;
    uint8_t minor;
    uint8_t patch;
    uint32_t build_number;
    std::string revision_string;
    
    bool operator==(const HardwareVersion& other) const {
        return major == other.major && 
               minor == other.minor && 
               patch == other.patch &&
               build_number == other.build_number;
    }
    
    bool operator>(const HardwareVersion& other) const {
        if (major != other.major) return major > other.major;
        if (minor != other.minor) return minor > other.minor;
        if (patch != other.patch) return patch > other.patch;
        return build_number > other.build_number;
    }
};

struct HardwareCapabilities {
    uint32_t max_spi_frequency_hz;
    uint32_t max_i2c_frequency_hz;
    uint32_t max_uart_baudrate;
    uint16_t adc_resolution_bits;
    uint16_t dac_resolution_bits;
    uint8_t dma_channels;
    uint8_t timer_channels;
    uint8_t interrupt_priorities;
    bool has_hardware_fpu;
    bool has_cache;
    bool has_mmu;
    bool has_watchdog;
    bool has_rtc;
    bool has_hardware_crc;
    bool has_hardware_encryption;
};

struct MemoryRegion {
    uintptr_t base_address;
    size_t size;
    bool cacheable;
    bool executable;
    bool writable;
    std::string name;
};

using InterruptHandler = std::function<void()>;
using DMACompleteCallback = std::function<void(HALResult)>;
using TimerCallback = std::function<void()>;

constexpr std::chrono::microseconds HAL_DEFAULT_TIMEOUT{1000};
constexpr uint32_t HAL_MAX_RETRY_COUNT = 3;
constexpr uint32_t HAL_WATCHDOG_TIMEOUT_MS = 100;

// Alias for HALResult for interface compatibility
using HALStatus = HALResult;

inline const char* hal_result_to_string(HALResult result) {
    switch (result) {
        case HALResult::SUCCESS: return "SUCCESS";
        case HALResult::ERROR_TIMEOUT: return "ERROR_TIMEOUT";
        case HALResult::ERROR_HARDWARE_FAULT: return "ERROR_HARDWARE_FAULT";
        case HALResult::ERROR_INVALID_PARAMETER: return "ERROR_INVALID_PARAMETER";
        case HALResult::ERROR_NOT_INITIALIZED: return "ERROR_NOT_INITIALIZED";
        case HALResult::ERROR_BUSY: return "ERROR_BUSY";
        case HALResult::ERROR_NOT_SUPPORTED: return "ERROR_NOT_SUPPORTED";
        case HALResult::ERROR_COMMUNICATION: return "ERROR_COMMUNICATION";
        case HALResult::ERROR_POWER_FAULT: return "ERROR_POWER_FAULT";
        default: return "UNKNOWN";
    }
}

} // namespace hal
} // namespace autopilot