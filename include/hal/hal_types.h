#pragma once

#include <cstdint>
#include <cstring>
#include <string>
#include <chrono>
#include <functional>
#include <array>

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
    ERROR_NO_DATA = -13,
    HARDWARE_COMPLIANCE_ERROR = -14,
    HARDWARE_INIT_ERROR = -15,
    BIT_TEST_FAILED = -16,
    CONNECTION_FAILED = -17,
    SIGNAL_INTEGRITY_ERROR = -18,
    ALREADY_STARTED = -19,
    TIMING_ERROR = -20,
    HARDWARE_START_ERROR = -21,
    NOT_STARTED = -22,
    READ_ERROR = -23,
    CALIBRATION_ERROR = -24,
    CONFIG_ERROR = -25,
    WRITE_ERROR = -26,
    INVALID_CALIBRATION = -27,
    SELF_TEST_FAILED = -28,
    CONTINUITY_ERROR = -29,
    NULL_POINTER_ERROR = -30,
    OPERATION_IN_PROGRESS = -31,
    FILE_OPERATION_ERROR = -32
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

// Raw sensor data container for hardware abstraction layer
// Supports multiple data sources: ADC, ARINC 429, digital buses, and discrete I/O
// Per IR-SIF-01, IR-SIF-02, IR-SIF-03 sensor interface requirements
struct RawSensorData {
    // ADC channel data for analog sensors (pressure, temperature, current)
    static constexpr size_t MAX_ADC_CHANNELS = 16;
    struct ADCChannelData {
        uint8_t channel_id{0};
        uint32_t raw_count{0};
        float voltage_v{0.0f};
        bool valid{false};
        bool overrange{false};
        bool underrange{false};
    };
    std::array<ADCChannelData, MAX_ADC_CHANNELS> adc_channels{};
    uint8_t num_adc_channels{0};

    // ARINC 429 word buffer for bus based sensor data
    static constexpr size_t MAX_ARINC_WORDS = 32;
    struct ARINC429WordData {
        uint8_t label{0};
        uint8_t sdi{0};
        uint32_t data{0};
        uint8_t ssm{0};
        uint32_t raw_word{0};
        bool parity_valid{false};
        bool data_valid{false};
        std::chrono::steady_clock::time_point timestamp{};
    };
    std::array<ARINC429WordData, MAX_ARINC_WORDS> arinc_words{};
    uint8_t num_arinc_words{0};

    // Named field data for structured sensor packets (GPS, INS)
    static constexpr size_t MAX_FIELDS = 64;
    struct FieldData {
        char name[32]{};
        union {
            double double_value;
            float float_value;
            int32_t int_value;
            bool bool_value;
            uint8_t bytes[8];
        } value{};
        enum class Type : uint8_t { NONE, DOUBLE, FLOAT, INT, BOOL, BYTES } type{Type::NONE};
        bool valid{false};
    };
    std::array<FieldData, MAX_FIELDS> fields{};
    uint8_t num_fields{0};

    // Discrete input states for digital sensor signals
    uint32_t discrete_inputs{0};
    uint32_t discrete_input_mask{0};

    // Timing and validity
    std::chrono::steady_clock::time_point timestamp{};
    uint32_t sequence_number{0};
    bool data_valid{false};

    // Source identification
    enum class DataSource : uint8_t {
        UNKNOWN = 0,
        ADC = 1,
        ARINC_429 = 2,
        ARINC_629 = 3,
        CAN = 4,
        MIL_STD_1553 = 5,
        DISCRETE_IO = 6,
        SERIAL = 7,
        MIXED = 8
    };
    DataSource source{DataSource::UNKNOWN};
    uint8_t channel_id{0};

    // Helper methods for accessing data
    bool hasADCChannel(uint8_t channel) const {
        for (uint8_t i = 0; i < num_adc_channels; ++i) {
            if (adc_channels[i].channel_id == channel) return true;
        }
        return false;
    }

    const ADCChannelData* getADCChannel(uint8_t channel) const {
        for (uint8_t i = 0; i < num_adc_channels; ++i) {
            if (adc_channels[i].channel_id == channel) return &adc_channels[i];
        }
        return nullptr;
    }

    bool hasARINCLabel(uint8_t label) const {
        for (uint8_t i = 0; i < num_arinc_words; ++i) {
            if (arinc_words[i].label == label && arinc_words[i].data_valid) return true;
        }
        return false;
    }

    const ARINC429WordData* getARINCWord(uint8_t label, uint8_t sdi = 0xFF) const {
        for (uint8_t i = 0; i < num_arinc_words; ++i) {
            if (arinc_words[i].label == label && arinc_words[i].data_valid) {
                if (sdi == 0xFF || arinc_words[i].sdi == sdi) {
                    return &arinc_words[i];
                }
            }
        }
        return nullptr;
    }

    const FieldData* getField(const char* name) const {
        for (uint8_t i = 0; i < num_fields; ++i) {
            if (std::strcmp(fields[i].name, name) == 0 && fields[i].valid) {
                return &fields[i];
            }
        }
        return nullptr;
    }

    bool getDiscreteInput(uint8_t bit_position) const {
        if (bit_position >= 32) return false;
        uint32_t mask = 1U << bit_position;
        return (discrete_input_mask & mask) && (discrete_inputs & mask);
    }
};
constexpr uint32_t HAL_MAX_RETRY_COUNT = 3;
constexpr uint32_t HAL_WATCHDOG_TIMEOUT_MS = 100;

// Sensor types for HAL factory
enum class SensorType {
    AIR_DATA,
    INERTIAL,
    NAVIGATION,
    GPS,
    RADAR_ALTIMETER,
    RADIO_ALTIMETER,
    WEATHER_RADAR,
    WINDSHEAR_DETECTION,
    ANGLE_OF_ATTACK,
    ENGINE,
    FUEL,
    ELECTRICAL,
    HYDRAULIC,
    TEMPERATURE,
    PRESSURE,
    UNKNOWN
};

// Hardware fault information for sensor monitoring
struct HardwareFault {
    enum class FaultType {
        NONE,
        COMMUNICATION_ERROR,
        SENSOR_FAILURE,
        POWER_FAULT,
        OVERTEMPERATURE,
        SIGNAL_OUT_OF_RANGE,
        CALIBRATION_ERROR,
        SELF_TEST_FAILURE
    };

    FaultType type{FaultType::NONE};
    std::string description;
    std::chrono::steady_clock::time_point timestamp{std::chrono::steady_clock::now()};
    bool active{false};
    uint32_t occurrence_count{0};
};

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