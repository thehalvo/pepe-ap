// GPIO Controller Interface for ARINC 429 Transceiver Hardware Abstraction
// DO-254 Level A/B Compliant Hardware Interface per SR-SIF-03, CR-HW-01
// Requirement References: IR-FCC-01, IR-SIF-01, IR-SIF-02, SR-SIF-03

#pragma once

#include "hal_types.h"
#include "arinc_hal_interface.h"
#include <cstdint>
#include <array>
#include <functional>
#include <atomic>
#include <chrono>
#include <map>
#include <string>

namespace autopilot {
namespace hal {

// GPIO Port identifiers for avionics hardware
enum class GPIOPort {
    PORT_A = 0,
    PORT_B = 1,
    PORT_C = 2,
    PORT_D = 3,
    PORT_E = 4,
    PORT_F = 5,
    PORT_G = 6,
    PORT_H = 7,
    PORT_I = 8,
    PORT_J = 9,
    PORT_K = 10
};

// GPIO direction configuration
enum class GPIODirection {
    INPUT = 0,
    OUTPUT = 1,
    BIDIRECTIONAL = 2
};

// GPIO output type configuration
enum class GPIOOutputType {
    PUSH_PULL = 0,
    OPEN_DRAIN = 1,
    OPEN_SOURCE = 2
};

// GPIO drive strength for signal integrity per DO-254
enum class GPIODriveStrength {
    LOW_2MA = 0,
    MEDIUM_4MA = 1,
    HIGH_8MA = 2,
    MAXIMUM_12MA = 3
};

// GPIO slew rate control for EMI compliance
enum class GPIOSlewRate {
    SLOW = 0,      // Reduced edge rates for EMI
    MEDIUM = 1,
    FAST = 2,      // Maximum edge rate
    ADAPTIVE = 3   // Hardware controlled based on load
};

// GPIO alternate function selection
enum class GPIOAlternateFunction {
    GPIO = 0,
    AF1_ARINC429_TX = 1,
    AF2_ARINC429_RX = 2,
    AF3_ARINC429_CLK = 3,
    AF4_SPI = 4,
    AF5_I2C = 5,
    AF6_UART = 6,
    AF7_TIMER = 7,
    AF8_INTERRUPT = 8,
    AF9_DMA_REQUEST = 9,
    AF10_ANALOG = 10
};

// GPIO interrupt trigger configuration
enum class GPIOInterruptTrigger {
    NONE = 0,
    RISING_EDGE = 1,
    FALLING_EDGE = 2,
    BOTH_EDGES = 3,
    LEVEL_HIGH = 4,
    LEVEL_LOW = 5
};

// GPIO pin configuration structure for ARINC 429 transceivers
struct GPIOPinConfig {
    GPIOPort port;
    uint8_t pin_number;                     // 0 to 15 typically
    GPIODirection direction;
    GPIOMode mode;
    GPIOPull pull;
    GPIOOutputType output_type;
    GPIODriveStrength drive_strength;
    GPIOSlewRate slew_rate;
    GPIOAlternateFunction alternate_function;
    GPIOInterruptTrigger interrupt_trigger;
    bool schmitt_trigger_enable;            // Input hysteresis
    bool glitch_filter_enable;              // Input noise filtering
    uint32_t glitch_filter_ns;              // Filter time constant
    bool initial_output_state;              // For outputs
    std::string name;                       // Descriptive name for logging

    // Default configuration
    GPIOPinConfig()
        : port(GPIOPort::PORT_A)
        , pin_number(0)
        , direction(GPIODirection::INPUT)
        , mode(GPIOMode::INPUT)
        , pull(GPIOPull::NONE)
        , output_type(GPIOOutputType::PUSH_PULL)
        , drive_strength(GPIODriveStrength::MEDIUM_4MA)
        , slew_rate(GPIOSlewRate::MEDIUM)
        , alternate_function(GPIOAlternateFunction::GPIO)
        , interrupt_trigger(GPIOInterruptTrigger::NONE)
        , schmitt_trigger_enable(true)
        , glitch_filter_enable(false)
        , glitch_filter_ns(0)
        , initial_output_state(false)
        , name("GPIO_UNNAMED") {}
};

// GPIO pin state for monitoring
struct GPIOPinState {
    bool input_level;
    bool output_level;
    bool interrupt_pending;
    uint64_t toggle_count;
    std::chrono::steady_clock::time_point last_change;
    bool configured;
    bool fault_detected;
};

// GPIO port statistics for compliance reporting
struct GPIOPortStatistics {
    uint64_t read_operations;
    uint64_t write_operations;
    uint64_t interrupt_count;
    uint64_t fault_count;
    std::chrono::microseconds max_access_latency;
    std::chrono::microseconds avg_access_latency;
    std::chrono::steady_clock::time_point last_access;
};

// GPIO interrupt callback type
using GPIOInterruptCallback = std::function<void(GPIOPort port, uint8_t pin, bool level)>;

// GPIO Controller interface for platform abstraction per SR-SIF-03
class GPIOController {
public:
    virtual ~GPIOController() = default;

    // Lifecycle management
    virtual HALResult initialize() = 0;
    virtual HALResult shutdown() = 0;
    virtual HALResult reset() = 0;

    // Pin configuration
    virtual HALResult configure_pin(const GPIOPinConfig& config) = 0;
    virtual HALResult configure_pins(const std::vector<GPIOPinConfig>& configs) = 0;
    virtual HALResult get_pin_config(GPIOPort port, uint8_t pin, GPIOPinConfig& config) const = 0;

    // Pin operations
    virtual HALResult set_pin(GPIOPort port, uint8_t pin, bool level) = 0;
    virtual HALResult get_pin(GPIOPort port, uint8_t pin, bool& level) const = 0;
    virtual HALResult toggle_pin(GPIOPort port, uint8_t pin) = 0;

    // Port operations (atomic 16-bit operations)
    virtual HALResult write_port(GPIOPort port, uint16_t value, uint16_t mask = 0xFFFF) = 0;
    virtual HALResult read_port(GPIOPort port, uint16_t& value) const = 0;

    // Interrupt management
    virtual HALResult enable_interrupt(GPIOPort port, uint8_t pin,
                                       GPIOInterruptTrigger trigger,
                                       GPIOInterruptCallback callback) = 0;
    virtual HALResult disable_interrupt(GPIOPort port, uint8_t pin) = 0;
    virtual HALResult clear_interrupt(GPIOPort port, uint8_t pin) = 0;
    virtual bool is_interrupt_pending(GPIOPort port, uint8_t pin) const = 0;

    // State and diagnostics
    virtual GPIOPinState get_pin_state(GPIOPort port, uint8_t pin) const = 0;
    virtual GPIOPortStatistics get_port_statistics(GPIOPort port) const = 0;
    virtual HALResult reset_statistics(GPIOPort port) = 0;

    // Built-in test per DR-FCC-06, SR-SIF-04
    virtual HALResult perform_bit() = 0;
    virtual HALResult perform_pin_loopback_test(GPIOPort port, uint8_t output_pin,
                                                uint8_t input_pin) = 0;

    // Lock pins to prevent reconfiguration during flight
    virtual HALResult lock_pin_configuration(GPIOPort port, uint8_t pin) = 0;
    virtual HALResult unlock_pin_configuration(GPIOPort port, uint8_t pin) = 0;
    virtual bool is_pin_locked(GPIOPort port, uint8_t pin) const = 0;
};

// ARINC 429 Transceiver GPIO Pin Mapping per SR-SIF-03
struct ARINC429GPIOMapping {
    // Transceiver chip select and control signals
    GPIOPinConfig chip_select;              // SPI chip select (active low)
    GPIOPinConfig reset_n;                  // Hardware reset (active low)
    GPIOPinConfig enable;                   // Transceiver enable

    // Transmitter signals
    GPIOPinConfig tx_enable;                // TX enable signal
    GPIOPinConfig tx_data;                  // TX data (if not SPI)
    GPIOPinConfig tx_clock;                 // TX clock output
    GPIOPinConfig tx_fifo_full;             // TX FIFO full indicator
    GPIOPinConfig tx_fifo_empty;            // TX FIFO empty indicator

    // Receiver signals
    GPIOPinConfig rx_enable;                // RX enable signal
    GPIOPinConfig rx_data;                  // RX data (if not SPI)
    GPIOPinConfig rx_clock;                 // RX clock input
    GPIOPinConfig rx_fifo_full;             // RX FIFO full indicator
    GPIOPinConfig rx_fifo_empty;            // RX FIFO empty indicator
    GPIOPinConfig rx_data_ready;            // RX data ready interrupt

    // Interrupt signals
    GPIOPinConfig int_n;                    // Combined interrupt (active low)
    GPIOPinConfig tx_int_n;                 // TX interrupt (active low)
    GPIOPinConfig rx_int_n;                 // RX interrupt (active low)
    GPIOPinConfig error_int_n;              // Error interrupt (active low)

    // Status signals
    GPIOPinConfig parity_error;             // Parity error indicator
    GPIOPinConfig framing_error;            // Framing error indicator
    GPIOPinConfig loopback_enable;          // Loopback mode enable

    // Clock signals
    GPIOPinConfig clock_select;             // Internal/external clock select
    GPIOPinConfig clock_input;              // External clock input
    GPIOPinConfig clock_output;             // Clock output for daisy chain

    // Label filtering (for transceivers with hardware filter pins)
    std::array<GPIOPinConfig, 8> label_select; // Label address bits
    GPIOPinConfig label_enable;             // Label filter enable

    // Channel identifier
    uint32_t channel_id;
    std::string channel_name;
};

// ARINC 429 Register Configuration Structure per DO-254 Level A/B
struct ARINC429RegisterConfig {
    // Control register configuration
    uint32_t control_reg_offset;
    uint32_t control_enable_mask;
    uint32_t control_reset_mask;
    uint32_t control_loopback_mask;
    uint32_t control_parity_mask;
    uint32_t control_high_speed_mask;

    // Status register configuration
    uint32_t status_reg_offset;
    uint32_t status_tx_ready_mask;
    uint32_t status_rx_ready_mask;
    uint32_t status_error_mask;
    uint32_t status_overflow_mask;

    // FIFO register configuration
    uint32_t tx_fifo_reg_offset;
    uint32_t rx_fifo_reg_offset;
    uint32_t fifo_depth;

    // Interrupt register configuration
    uint32_t int_enable_reg_offset;
    uint32_t int_status_reg_offset;
    uint32_t int_clear_reg_offset;

    // Timing configuration
    uint32_t clock_divider_reg_offset;
    uint32_t bit_timing_reg_offset;

    // Label filter configuration
    uint32_t label_filter_base_offset;
    uint32_t label_filter_size;

    // Self test register
    uint32_t self_test_reg_offset;
    uint32_t self_test_enable_mask;
    uint32_t self_test_pass_mask;
};

// Platform-specific ARINC 429 initialization sequence
struct ARINC429InitSequence {
    struct InitStep {
        enum class Type {
            WRITE_REGISTER,
            READ_VERIFY,
            DELAY_US,
            GPIO_SET,
            GPIO_CLEAR,
            GPIO_PULSE,
            WAIT_STATUS,
            CALLBACK
        };

        Type type;
        uint32_t register_offset;
        uint32_t value;
        uint32_t mask;
        uint32_t timeout_us;
        GPIOPort gpio_port;
        uint8_t gpio_pin;
        std::string description;
        std::function<HALResult()> callback;
    };

    std::vector<InitStep> power_on_sequence;
    std::vector<InitStep> reset_sequence;
    std::vector<InitStep> enable_tx_sequence;
    std::vector<InitStep> enable_rx_sequence;
    std::vector<InitStep> shutdown_sequence;
    std::vector<InitStep> self_test_sequence;
};

// Interrupt Controller configuration for ARINC 429
struct ARINC429InterruptConfig {
    uint32_t irq_number;
    InterruptPriority priority;
    bool edge_triggered;                    // true = edge, false = level
    bool active_low;
    bool nmi_capable;                       // Can be configured as NMI
    uint32_t affinity_mask;                 // CPU affinity for multi-core

    // Nested Vectored Interrupt Controller (NVIC) configuration
    uint8_t preemption_priority;
    uint8_t sub_priority;

    // Interrupt latency requirements per PR-FCC-01
    uint32_t max_latency_us;
    uint32_t target_latency_us;

    // Interrupt statistics
    mutable uint64_t interrupt_count;
    mutable std::chrono::microseconds max_observed_latency;
    mutable std::chrono::microseconds min_observed_latency;
    mutable std::chrono::microseconds avg_observed_latency;
};

// Complete platform configuration for ARINC 429 transceiver
struct ARINC429PlatformConfig {
    // Hardware identification
    ARINC429HAL::HardwareConfig::TransceiverType transceiver_type;
    std::string platform_name;
    BoardType board_type;
    HardwareVersion hardware_version;

    // Memory mapped base address
    uintptr_t base_address;
    uint32_t address_space_size;

    // GPIO configuration
    ARINC429GPIOMapping gpio_mapping;

    // Register configuration
    ARINC429RegisterConfig register_config;

    // Initialization sequences
    ARINC429InitSequence init_sequence;

    // Interrupt configuration
    ARINC429InterruptConfig interrupt_config;

    // DO-254 compliance information
    std::string hardware_design_assurance_level;  // "A", "B", "C", "D"
    std::string certification_reference;
    bool bit_support;                       // Built-in test capability
    bool pbit_support;                      // Power-on BIT
    bool cbit_support;                      // Continuous BIT
    bool ibit_support;                      // Initiated BIT

    // Timing constraints per PR-FCC-01, PR-FCC-02
    uint32_t max_cycle_time_us;             // 20000us for 50Hz
    uint32_t max_latency_us;                // 40000us total loop delay

    // Power consumption limits
    float max_power_consumption_w;
    float typical_power_consumption_w;

    // Environmental limits
    float min_operating_temp_c;
    float max_operating_temp_c;
    float min_storage_temp_c;
    float max_storage_temp_c;
};

// Factory for creating platform-specific GPIO controllers
class GPIOControllerFactory {
public:
    static std::unique_ptr<GPIOController> create_controller(HardwarePlatform platform);
    static std::unique_ptr<GPIOController> create_controller(BoardType board_type);
    static std::vector<HardwarePlatform> get_supported_platforms();
};

// Factory for ARINC 429 platform configurations
class ARINC429PlatformConfigFactory {
public:
    // Create configuration for specific transceiver on specific platform
    static ARINC429PlatformConfig create_config(
        ARINC429HAL::HardwareConfig::TransceiverType transceiver_type,
        HardwarePlatform platform,
        uint32_t channel_id);

    // Validate configuration against DO-254 requirements
    static bool validate_config(const ARINC429PlatformConfig& config);

    // Get default GPIO mapping for transceiver type
    static ARINC429GPIOMapping get_default_gpio_mapping(
        ARINC429HAL::HardwareConfig::TransceiverType transceiver_type,
        HardwarePlatform platform,
        uint32_t channel_id);

    // Get register configuration for transceiver type
    static ARINC429RegisterConfig get_register_config(
        ARINC429HAL::HardwareConfig::TransceiverType transceiver_type);

    // Get initialization sequence for transceiver type
    static ARINC429InitSequence get_init_sequence(
        ARINC429HAL::HardwareConfig::TransceiverType transceiver_type);

    // Generate certification evidence for DO-254 compliance
    static std::string generate_compliance_report(const ARINC429PlatformConfig& config);
};

} // namespace hal
} // namespace autopilot
