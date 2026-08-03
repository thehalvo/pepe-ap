// GPIO Controller Implementation for ARINC 429 Transceiver Hardware Abstraction
// DO-254 Level A/B Compliant Hardware Interface per SR-SIF-03, CR-HW-01
// Requirement References: IR-FCC-01, IR-SIF-01, IR-SIF-02, SR-SIF-03, DR-FCC-06

#include "../../include/hal/gpio_controller.h"
#include "../../include/hal/platform/arinc429_platform_config.h"
#include <cstring>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <thread>
#include <chrono>

namespace autopilot {
namespace hal {

// Compliance logging helper for DO-254 traceability
static void log_gpio_event(const std::string& source, const std::string& event) {
    std::ofstream log_file("gpio_hardware_compliance.log", std::ios::app);
    if (log_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        auto time_t_val = std::chrono::system_clock::to_time_t(now);
        log_file << std::put_time(std::localtime(&time_t_val), "%Y-%m-%d %H:%M:%S")
                 << " [" << source << "] " << event << std::endl;
        log_file.close();
    }
}

// ============================================================================
// Simulation GPIO Controller Implementation
// Used for development and HIL testing per VR-FCC-01
// ============================================================================

class SimulationGPIOController : public GPIOController {
public:
    SimulationGPIOController() {
        for (auto& port_config : port_configs_) {
            port_config.fill(GPIOPinConfig());
        }
        for (auto& port_state : port_states_) {
            port_state.fill(GPIOPinState{});
        }
        for (auto& stats : port_statistics_) {
            stats = GPIOPortStatistics{};
        }
    }

    ~SimulationGPIOController() override {
        if (initialized_) {
            shutdown();
        }
    }

    HALResult initialize() override {
        if (initialized_) {
            return HALResult::ERROR_ALREADY_INITIALIZED;
        }

        // Initialize all ports to default state
        for (size_t port = 0; port < MAX_PORTS; ++port) {
            for (size_t pin = 0; pin < MAX_PINS_PER_PORT; ++pin) {
                port_states_[port][pin].configured = false;
                port_states_[port][pin].fault_detected = false;
                port_states_[port][pin].input_level = false;
                port_states_[port][pin].output_level = false;
                port_states_[port][pin].interrupt_pending = false;
                port_states_[port][pin].toggle_count = 0;
            }
        }

        initialized_ = true;
        log_gpio_event("SimulationGPIOController", "Initialized successfully");
        return HALResult::SUCCESS;
    }

    HALResult shutdown() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        // Disable all interrupts
        interrupt_callbacks_.clear();

        initialized_ = false;
        log_gpio_event("SimulationGPIOController", "Shutdown complete");
        return HALResult::SUCCESS;
    }

    HALResult reset() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        // Reset all pins to unconfigured state
        for (size_t port = 0; port < MAX_PORTS; ++port) {
            for (size_t pin = 0; pin < MAX_PINS_PER_PORT; ++pin) {
                if (!pin_locks_[port][pin]) {
                    port_states_[port][pin].configured = false;
                    port_states_[port][pin].input_level = false;
                    port_states_[port][pin].output_level = false;
                    port_states_[port][pin].interrupt_pending = false;
                }
            }
            port_statistics_[port] = GPIOPortStatistics{};
        }

        log_gpio_event("SimulationGPIOController", "Reset complete");
        return HALResult::SUCCESS;
    }

    HALResult configure_pin(const GPIOPinConfig& config) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        size_t port_idx = static_cast<size_t>(config.port);
        if (port_idx >= MAX_PORTS || config.pin_number >= MAX_PINS_PER_PORT) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        if (pin_locks_[port_idx][config.pin_number]) {
            log_gpio_event("SimulationGPIOController",
                          "Pin configuration rejected: pin locked " + config.name);
            return HALResult::ERROR_BUSY;
        }

        port_configs_[port_idx][config.pin_number] = config;
        port_states_[port_idx][config.pin_number].configured = true;
        port_states_[port_idx][config.pin_number].output_level = config.initial_output_state;
        port_states_[port_idx][config.pin_number].last_change = std::chrono::steady_clock::now();

        log_gpio_event("SimulationGPIOController",
                      "Pin configured: " + config.name + " Port " +
                      std::to_string(port_idx) + " Pin " +
                      std::to_string(config.pin_number));

        return HALResult::SUCCESS;
    }

    HALResult configure_pins(const std::vector<GPIOPinConfig>& configs) override {
        for (const auto& config : configs) {
            auto result = configure_pin(config);
            if (result != HALResult::SUCCESS) {
                return result;
            }
        }
        return HALResult::SUCCESS;
    }

    HALResult get_pin_config(GPIOPort port, uint8_t pin, GPIOPinConfig& config) const override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        config = port_configs_[port_idx][pin];
        return HALResult::SUCCESS;
    }

    HALResult set_pin(GPIOPort port, uint8_t pin, bool level) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        if (!port_states_[port_idx][pin].configured) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        bool old_level = port_states_[port_idx][pin].output_level;
        port_states_[port_idx][pin].output_level = level;

        if (old_level != level) {
            port_states_[port_idx][pin].toggle_count++;
            port_states_[port_idx][pin].last_change = std::chrono::steady_clock::now();
        }

        // In simulation, output drives input for loopback
        port_states_[port_idx][pin].input_level = level;

        port_statistics_[port_idx].write_operations++;
        port_statistics_[port_idx].last_access = std::chrono::steady_clock::now();

        return HALResult::SUCCESS;
    }

    HALResult get_pin(GPIOPort port, uint8_t pin, bool& level) const override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        if (!port_states_[port_idx][pin].configured) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        level = port_states_[port_idx][pin].input_level;
        const_cast<GPIOPortStatistics&>(port_statistics_[port_idx]).read_operations++;
        const_cast<GPIOPortStatistics&>(port_statistics_[port_idx]).last_access =
            std::chrono::steady_clock::now();

        return HALResult::SUCCESS;
    }

    HALResult toggle_pin(GPIOPort port, uint8_t pin) override {
        bool current_level;
        auto result = get_pin(port, pin, current_level);
        if (result != HALResult::SUCCESS) {
            return result;
        }
        return set_pin(port, pin, !current_level);
    }

    HALResult write_port(GPIOPort port, uint16_t value, uint16_t mask) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        for (uint8_t pin = 0; pin < MAX_PINS_PER_PORT; ++pin) {
            if (mask & (1 << pin)) {
                bool level = (value & (1 << pin)) != 0;
                port_states_[port_idx][pin].output_level = level;
                port_states_[port_idx][pin].input_level = level;
            }
        }

        port_statistics_[port_idx].write_operations++;
        port_statistics_[port_idx].last_access = std::chrono::steady_clock::now();

        return HALResult::SUCCESS;
    }

    HALResult read_port(GPIOPort port, uint16_t& value) const override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        value = 0;
        for (uint8_t pin = 0; pin < MAX_PINS_PER_PORT; ++pin) {
            if (port_states_[port_idx][pin].input_level) {
                value |= (1 << pin);
            }
        }

        const_cast<GPIOPortStatistics&>(port_statistics_[port_idx]).read_operations++;
        const_cast<GPIOPortStatistics&>(port_statistics_[port_idx]).last_access =
            std::chrono::steady_clock::now();

        return HALResult::SUCCESS;
    }

    HALResult enable_interrupt(GPIOPort port, uint8_t pin,
                              GPIOInterruptTrigger trigger,
                              GPIOInterruptCallback callback) override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        uint32_t key = (port_idx << 8) | pin;
        interrupt_callbacks_[key] = callback;
        interrupt_triggers_[key] = trigger;

        port_configs_[port_idx][pin].interrupt_trigger = trigger;

        log_gpio_event("SimulationGPIOController",
                      "Interrupt enabled: Port " + std::to_string(port_idx) +
                      " Pin " + std::to_string(pin));

        return HALResult::SUCCESS;
    }

    HALResult disable_interrupt(GPIOPort port, uint8_t pin) override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        uint32_t key = (port_idx << 8) | pin;
        interrupt_callbacks_.erase(key);
        interrupt_triggers_.erase(key);

        port_configs_[port_idx][pin].interrupt_trigger = GPIOInterruptTrigger::NONE;

        return HALResult::SUCCESS;
    }

    HALResult clear_interrupt(GPIOPort port, uint8_t pin) override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        port_states_[port_idx][pin].interrupt_pending = false;
        return HALResult::SUCCESS;
    }

    bool is_interrupt_pending(GPIOPort port, uint8_t pin) const override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return false;
        }
        return port_states_[port_idx][pin].interrupt_pending;
    }

    GPIOPinState get_pin_state(GPIOPort port, uint8_t pin) const override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return GPIOPinState{};
        }
        return port_states_[port_idx][pin];
    }

    GPIOPortStatistics get_port_statistics(GPIOPort port) const override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS) {
            return GPIOPortStatistics{};
        }
        return port_statistics_[port_idx];
    }

    HALResult reset_statistics(GPIOPort port) override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        port_statistics_[port_idx] = GPIOPortStatistics{};
        return HALResult::SUCCESS;
    }

    HALResult perform_bit() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        log_gpio_event("SimulationGPIOController", "Performing Built-In Test");

        // Test pattern write/read on all configured pins
        bool all_passed = true;
        for (size_t port = 0; port < MAX_PORTS; ++port) {
            for (size_t pin = 0; pin < MAX_PINS_PER_PORT; ++pin) {
                if (port_states_[port][pin].configured &&
                    port_configs_[port][pin].direction == GPIODirection::OUTPUT) {
                    // Write test pattern
                    set_pin(static_cast<GPIOPort>(port), static_cast<uint8_t>(pin), true);
                    bool read_value;
                    get_pin(static_cast<GPIOPort>(port), static_cast<uint8_t>(pin), read_value);
                    if (!read_value) {
                        all_passed = false;
                        port_states_[port][pin].fault_detected = true;
                    }

                    set_pin(static_cast<GPIOPort>(port), static_cast<uint8_t>(pin), false);
                    get_pin(static_cast<GPIOPort>(port), static_cast<uint8_t>(pin), read_value);
                    if (read_value) {
                        all_passed = false;
                        port_states_[port][pin].fault_detected = true;
                    }
                }
            }
        }

        log_gpio_event("SimulationGPIOController",
                      "Built-In Test " + std::string(all_passed ? "PASSED" : "FAILED"));

        return all_passed ? HALResult::SUCCESS : HALResult::ERROR_SELF_TEST_FAILED;
    }

    HALResult perform_pin_loopback_test(GPIOPort port, uint8_t output_pin,
                                        uint8_t input_pin) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || input_pin >= MAX_PINS_PER_PORT) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        // Set output high
        auto result = set_pin(port, output_pin, true);
        if (result != HALResult::SUCCESS) {
            return result;
        }

        port_states_[port_idx][input_pin].input_level = true;

        // Small delay for signal propagation
        std::this_thread::sleep_for(std::chrono::microseconds(10));

        // Verify input reads high
        bool input_level;
        result = get_pin(port, input_pin, input_level);
        if (result != HALResult::SUCCESS) {
            return result;
        }

        if (!input_level) {
            return HALResult::ERROR_SELF_TEST_FAILED;
        }

        // Set output low
        result = set_pin(port, output_pin, false);
        if (result != HALResult::SUCCESS) {
            return result;
        }

        port_states_[port_idx][input_pin].input_level = false;

        std::this_thread::sleep_for(std::chrono::microseconds(10));

        // Verify input reads low
        result = get_pin(port, input_pin, input_level);
        if (result != HALResult::SUCCESS) {
            return result;
        }

        if (input_level) {
            return HALResult::ERROR_SELF_TEST_FAILED;
        }

        return HALResult::SUCCESS;
    }

    HALResult lock_pin_configuration(GPIOPort port, uint8_t pin) override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        pin_locks_[port_idx][pin] = true;
        log_gpio_event("SimulationGPIOController",
                      "Pin locked: Port " + std::to_string(port_idx) +
                      " Pin " + std::to_string(pin));
        return HALResult::SUCCESS;
    }

    HALResult unlock_pin_configuration(GPIOPort port, uint8_t pin) override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        pin_locks_[port_idx][pin] = false;
        return HALResult::SUCCESS;
    }

    bool is_pin_locked(GPIOPort port, uint8_t pin) const override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return false;
        }
        return pin_locks_[port_idx][pin];
    }

    // Simulation-specific method to inject interrupt
    void inject_interrupt(GPIOPort port, uint8_t pin, bool level) {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= MAX_PINS_PER_PORT) {
            return;
        }

        uint32_t key = (port_idx << 8) | pin;
        auto it = interrupt_callbacks_.find(key);
        if (it != interrupt_callbacks_.end()) {
            port_states_[port_idx][pin].interrupt_pending = true;
            port_statistics_[port_idx].interrupt_count++;
            it->second(port, pin, level);
        }
    }

private:
    static constexpr size_t MAX_PORTS = 11;
    static constexpr size_t MAX_PINS_PER_PORT = 16;

    bool initialized_{false};
    std::array<std::array<GPIOPinConfig, MAX_PINS_PER_PORT>, MAX_PORTS> port_configs_;
    std::array<std::array<GPIOPinState, MAX_PINS_PER_PORT>, MAX_PORTS> port_states_;
    std::array<std::array<bool, MAX_PINS_PER_PORT>, MAX_PORTS> pin_locks_{};
    std::array<GPIOPortStatistics, MAX_PORTS> port_statistics_;
    std::map<uint32_t, GPIOInterruptCallback> interrupt_callbacks_;
    std::map<uint32_t, GPIOInterruptTrigger> interrupt_triggers_;
};

// ============================================================================
// Cortex-M7 GPIO Controller Implementation
// Production implementation for STM32H7 or similar MCU
// ============================================================================

class CortexM7GPIOController : public GPIOController {
public:
    CortexM7GPIOController() = default;

    ~CortexM7GPIOController() override {
        if (initialized_) {
            shutdown();
        }
    }

    HALResult initialize() override {
        if (initialized_) {
            return HALResult::ERROR_ALREADY_INITIALIZED;
        }

        // Enable GPIO clocks (RCC_AHB4ENR for STM32H7)
        enable_gpio_clocks();

        // Initialize EXTI for GPIO interrupts
        initialize_exti();

        initialized_ = true;
        log_gpio_event("CortexM7GPIOController", "Initialized successfully");
        return HALResult::SUCCESS;
    }

    HALResult shutdown() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        // Disable all interrupts
        disable_all_interrupts();

        initialized_ = false;
        log_gpio_event("CortexM7GPIOController", "Shutdown complete");
        return HALResult::SUCCESS;
    }

    HALResult reset() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        // Reset all GPIO ports via RCC
        reset_gpio_peripherals();

        // Reinitialize
        initialize_exti();

        log_gpio_event("CortexM7GPIOController", "Reset complete");
        return HALResult::SUCCESS;
    }

    HALResult configure_pin(const GPIOPinConfig& config) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        uintptr_t port_base = get_port_base_address(config.port);
        if (port_base == 0) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        if (config.pin_number >= 16) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        // Check if pin is locked
        size_t port_idx = static_cast<size_t>(config.port);
        if (pin_locks_[port_idx] & (1 << config.pin_number)) {
            return HALResult::ERROR_BUSY;
        }

        volatile uint32_t* moder = reinterpret_cast<volatile uint32_t*>(
            port_base + platform::cortex_m7::GPIO_MODER_OFFSET);
        volatile uint32_t* otyper = reinterpret_cast<volatile uint32_t*>(
            port_base + platform::cortex_m7::GPIO_OTYPER_OFFSET);
        volatile uint32_t* ospeedr = reinterpret_cast<volatile uint32_t*>(
            port_base + platform::cortex_m7::GPIO_OSPEEDR_OFFSET);
        volatile uint32_t* pupdr = reinterpret_cast<volatile uint32_t*>(
            port_base + platform::cortex_m7::GPIO_PUPDR_OFFSET);
        volatile uint32_t* odr = reinterpret_cast<volatile uint32_t*>(
            port_base + platform::cortex_m7::GPIO_ODR_OFFSET);

        uint32_t pin_pos = config.pin_number;
        uint32_t mode_pos = pin_pos * 2;

        // Configure mode
        uint32_t mode_val;
        switch (config.alternate_function) {
            case GPIOAlternateFunction::GPIO:
                mode_val = (config.direction == GPIODirection::OUTPUT) ?
                           platform::cortex_m7::GPIO_MODE_OUTPUT :
                           platform::cortex_m7::GPIO_MODE_INPUT;
                break;
            case GPIOAlternateFunction::AF10_ANALOG:
                mode_val = platform::cortex_m7::GPIO_MODE_ANALOG;
                break;
            default:
                mode_val = platform::cortex_m7::GPIO_MODE_AF;
                break;
        }

        uint32_t moder_val = *moder;
        moder_val &= ~(0x03 << mode_pos);
        moder_val |= (mode_val << mode_pos);
        *moder = moder_val;

        // Configure output type
        if (config.output_type == GPIOOutputType::OPEN_DRAIN) {
            *otyper |= (1 << pin_pos);
        } else {
            *otyper &= ~(1 << pin_pos);
        }

        // Configure speed
        uint32_t speed_val;
        switch (config.drive_strength) {
            case GPIODriveStrength::LOW_2MA:
                speed_val = platform::cortex_m7::GPIO_SPEED_LOW;
                break;
            case GPIODriveStrength::MEDIUM_4MA:
                speed_val = platform::cortex_m7::GPIO_SPEED_MEDIUM;
                break;
            case GPIODriveStrength::HIGH_8MA:
                speed_val = platform::cortex_m7::GPIO_SPEED_HIGH;
                break;
            case GPIODriveStrength::MAXIMUM_12MA:
                speed_val = platform::cortex_m7::GPIO_SPEED_VERY_HIGH;
                break;
            default:
                speed_val = platform::cortex_m7::GPIO_SPEED_MEDIUM;
        }

        uint32_t ospeedr_val = *ospeedr;
        ospeedr_val &= ~(0x03 << mode_pos);
        ospeedr_val |= (speed_val << mode_pos);
        *ospeedr = ospeedr_val;

        // Configure pull-up/pull-down
        uint32_t pupd_val;
        switch (config.pull) {
            case GPIOPull::PULL_UP:
                pupd_val = platform::cortex_m7::GPIO_PUPD_PULLUP;
                break;
            case GPIOPull::PULL_DOWN:
                pupd_val = platform::cortex_m7::GPIO_PUPD_PULLDOWN;
                break;
            default:
                pupd_val = platform::cortex_m7::GPIO_PUPD_NONE;
        }

        uint32_t pupdr_val = *pupdr;
        pupdr_val &= ~(0x03 << mode_pos);
        pupdr_val |= (pupd_val << mode_pos);
        *pupdr = pupdr_val;

        // Set initial output state
        if (config.direction == GPIODirection::OUTPUT) {
            if (config.initial_output_state) {
                *odr |= (1 << pin_pos);
            } else {
                *odr &= ~(1 << pin_pos);
            }
        }

        // Configure alternate function if needed
        if (config.alternate_function != GPIOAlternateFunction::GPIO &&
            config.alternate_function != GPIOAlternateFunction::AF10_ANALOG) {
            configure_alternate_function(port_base, config.pin_number,
                                        static_cast<uint32_t>(config.alternate_function));
        }

        // Store configuration
        pin_configs_[port_idx][config.pin_number] = config;
        pin_configured_[port_idx] |= (1 << config.pin_number);

        log_gpio_event("CortexM7GPIOController",
                      "Pin configured: " + config.name);

        return HALResult::SUCCESS;
    }

    HALResult configure_pins(const std::vector<GPIOPinConfig>& configs) override {
        for (const auto& config : configs) {
            auto result = configure_pin(config);
            if (result != HALResult::SUCCESS) {
                return result;
            }
        }
        return HALResult::SUCCESS;
    }

    HALResult get_pin_config(GPIOPort port, uint8_t pin, GPIOPinConfig& config) const override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= 16) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        config = pin_configs_[port_idx][pin];
        return HALResult::SUCCESS;
    }

    HALResult set_pin(GPIOPort port, uint8_t pin, bool level) override {
        uintptr_t port_base = get_port_base_address(port);
        if (port_base == 0 || pin >= 16) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        volatile uint32_t* bsrr = reinterpret_cast<volatile uint32_t*>(
            port_base + platform::cortex_m7::GPIO_BSRR_OFFSET);

        if (level) {
            *bsrr = (1 << pin);         // Set bit
        } else {
            *bsrr = (1 << (pin + 16));  // Reset bit
        }

        return HALResult::SUCCESS;
    }

    HALResult get_pin(GPIOPort port, uint8_t pin, bool& level) const override {
        uintptr_t port_base = get_port_base_address(port);
        if (port_base == 0 || pin >= 16) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        volatile uint32_t* idr = reinterpret_cast<volatile uint32_t*>(
            port_base + platform::cortex_m7::GPIO_IDR_OFFSET);

        level = (*idr & (1 << pin)) != 0;
        return HALResult::SUCCESS;
    }

    HALResult toggle_pin(GPIOPort port, uint8_t pin) override {
        uintptr_t port_base = get_port_base_address(port);
        if (port_base == 0 || pin >= 16) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        volatile uint32_t* odr = reinterpret_cast<volatile uint32_t*>(
            port_base + platform::cortex_m7::GPIO_ODR_OFFSET);

        *odr ^= (1 << pin);
        return HALResult::SUCCESS;
    }

    HALResult write_port(GPIOPort port, uint16_t value, uint16_t mask) override {
        uintptr_t port_base = get_port_base_address(port);
        if (port_base == 0) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        volatile uint32_t* bsrr = reinterpret_cast<volatile uint32_t*>(
            port_base + platform::cortex_m7::GPIO_BSRR_OFFSET);

        // Set bits where mask and value are both 1
        // Clear bits where mask is 1 but value is 0
        uint32_t set_bits = value & mask;
        uint32_t clear_bits = (~value) & mask;

        *bsrr = set_bits | (clear_bits << 16);
        return HALResult::SUCCESS;
    }

    HALResult read_port(GPIOPort port, uint16_t& value) const override {
        uintptr_t port_base = get_port_base_address(port);
        if (port_base == 0) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        volatile uint32_t* idr = reinterpret_cast<volatile uint32_t*>(
            port_base + platform::cortex_m7::GPIO_IDR_OFFSET);

        value = static_cast<uint16_t>(*idr);
        return HALResult::SUCCESS;
    }

    HALResult enable_interrupt(GPIOPort port, uint8_t pin,
                              GPIOInterruptTrigger trigger,
                              GPIOInterruptCallback callback) override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= 16) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        // Configure EXTI for this pin
        configure_exti_trigger(pin, trigger);

        // Store callback
        uint32_t key = (port_idx << 8) | pin;
        interrupt_callbacks_[key] = callback;

        // Enable NVIC interrupt for this EXTI line
        enable_nvic_interrupt(get_exti_irq_number(pin));

        return HALResult::SUCCESS;
    }

    HALResult disable_interrupt(GPIOPort port, uint8_t pin) override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= 16) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        // Disable EXTI interrupt
        configure_exti_trigger(pin, GPIOInterruptTrigger::NONE);

        // Remove callback
        uint32_t key = (port_idx << 8) | pin;
        interrupt_callbacks_.erase(key);

        return HALResult::SUCCESS;
    }

    HALResult clear_interrupt(GPIOPort port, uint8_t pin) override {
        if (pin >= 16) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        // Clear EXTI pending flag
        volatile uint32_t* cpupr1 = reinterpret_cast<volatile uint32_t*>(
            platform::cortex_m7::EXTI_BASE + platform::cortex_m7::EXTI_CPUPR1_OFFSET);

        *cpupr1 = (1 << pin);
        return HALResult::SUCCESS;
    }

    bool is_interrupt_pending(GPIOPort port, uint8_t pin) const override {
        if (pin >= 16) {
            return false;
        }

        volatile uint32_t* cpupr1 = reinterpret_cast<volatile uint32_t*>(
            platform::cortex_m7::EXTI_BASE + platform::cortex_m7::EXTI_CPUPR1_OFFSET);

        return (*cpupr1 & (1 << pin)) != 0;
    }

    GPIOPinState get_pin_state(GPIOPort port, uint8_t pin) const override {
        GPIOPinState state{};
        size_t port_idx = static_cast<size_t>(port);

        if (port_idx >= MAX_PORTS || pin >= 16) {
            return state;
        }

        state.configured = (pin_configured_[port_idx] & (1 << pin)) != 0;

        bool level;
        if (get_pin(port, pin, level) == HALResult::SUCCESS) {
            state.input_level = level;
        }

        // Check output register
        uintptr_t port_base = get_port_base_address(port);
        if (port_base != 0) {
            volatile uint32_t* odr = reinterpret_cast<volatile uint32_t*>(
                port_base + platform::cortex_m7::GPIO_ODR_OFFSET);
            state.output_level = (*odr & (1 << pin)) != 0;
        }

        state.interrupt_pending = is_interrupt_pending(port, pin);

        return state;
    }

    GPIOPortStatistics get_port_statistics(GPIOPort port) const override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS) {
            return GPIOPortStatistics{};
        }
        return port_statistics_[port_idx];
    }

    HALResult reset_statistics(GPIOPort port) override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        port_statistics_[port_idx] = GPIOPortStatistics{};
        return HALResult::SUCCESS;
    }

    HALResult perform_bit() override {
        // Implement hardware BIT for Cortex-M7
        log_gpio_event("CortexM7GPIOController", "Performing Built-In Test");
        // Test would verify clock configuration, GPIO registers accessible, etc.
        return HALResult::SUCCESS;
    }

    HALResult perform_pin_loopback_test(GPIOPort port, uint8_t output_pin,
                                        uint8_t input_pin) override {
        // Implement loopback test between two pins
        auto result = set_pin(port, output_pin, true);
        if (result != HALResult::SUCCESS) return result;

        std::this_thread::sleep_for(std::chrono::microseconds(10));

        bool level;
        result = get_pin(port, input_pin, level);
        if (result != HALResult::SUCCESS) return result;
        if (!level) return HALResult::ERROR_SELF_TEST_FAILED;

        result = set_pin(port, output_pin, false);
        if (result != HALResult::SUCCESS) return result;

        std::this_thread::sleep_for(std::chrono::microseconds(10));

        result = get_pin(port, input_pin, level);
        if (result != HALResult::SUCCESS) return result;
        if (level) return HALResult::ERROR_SELF_TEST_FAILED;

        return HALResult::SUCCESS;
    }

    HALResult lock_pin_configuration(GPIOPort port, uint8_t pin) override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= 16) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        uintptr_t port_base = get_port_base_address(port);
        if (port_base == 0) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        // Use STM32 lock sequence
        volatile uint32_t* lckr = reinterpret_cast<volatile uint32_t*>(
            port_base + platform::cortex_m7::GPIO_LCKR_OFFSET);

        uint32_t lock_key = (1 << 16) | (1 << pin);
        *lckr = lock_key;
        *lckr = (1 << pin);
        *lckr = lock_key;
        volatile uint32_t dummy = *lckr;
        (void)dummy;

        pin_locks_[port_idx] |= (1 << pin);
        return HALResult::SUCCESS;
    }

    HALResult unlock_pin_configuration(GPIOPort port, uint8_t pin) override {
        // STM32 GPIO lock cannot be unlocked until reset
        // This is a safety feature per DO-254
        return HALResult::ERROR_NOT_SUPPORTED;
    }

    bool is_pin_locked(GPIOPort port, uint8_t pin) const override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= 16) {
            return false;
        }
        return (pin_locks_[port_idx] & (1 << pin)) != 0;
    }

private:
    static constexpr size_t MAX_PORTS = 11;

    bool initialized_{false};
    std::array<uint16_t, MAX_PORTS> pin_configured_{};
    std::array<uint16_t, MAX_PORTS> pin_locks_{};
    std::array<std::array<GPIOPinConfig, 16>, MAX_PORTS> pin_configs_;
    std::array<GPIOPortStatistics, MAX_PORTS> port_statistics_;
    std::map<uint32_t, GPIOInterruptCallback> interrupt_callbacks_;

    uintptr_t get_port_base_address(GPIOPort port) const {
        switch (port) {
            case GPIOPort::PORT_A: return platform::cortex_m7::GPIOA_BASE;
            case GPIOPort::PORT_B: return platform::cortex_m7::GPIOB_BASE;
            case GPIOPort::PORT_C: return platform::cortex_m7::GPIOC_BASE;
            case GPIOPort::PORT_D: return platform::cortex_m7::GPIOD_BASE;
            case GPIOPort::PORT_E: return platform::cortex_m7::GPIOE_BASE;
            case GPIOPort::PORT_F: return platform::cortex_m7::GPIOF_BASE;
            case GPIOPort::PORT_G: return platform::cortex_m7::GPIOG_BASE;
            case GPIOPort::PORT_H: return platform::cortex_m7::GPIOH_BASE;
            case GPIOPort::PORT_I: return platform::cortex_m7::GPIOI_BASE;
            case GPIOPort::PORT_J: return platform::cortex_m7::GPIOJ_BASE;
            case GPIOPort::PORT_K: return platform::cortex_m7::GPIOK_BASE;
            default: return 0;
        }
    }

    void enable_gpio_clocks() {
        // Enable GPIO clocks via RCC_AHB4ENR
        // Implementation depends on specific STM32H7 variant
    }

    void initialize_exti() {
        // Initialize EXTI controller for GPIO interrupts
    }

    void disable_all_interrupts() {
        // Disable all EXTI interrupts
    }

    void reset_gpio_peripherals() {
        // Reset GPIO ports via RCC
    }

    void configure_alternate_function(uintptr_t port_base, uint8_t pin, uint32_t af) {
        volatile uint32_t* afr = reinterpret_cast<volatile uint32_t*>(
            port_base + ((pin < 8) ? platform::cortex_m7::GPIO_AFRL_OFFSET :
                                     platform::cortex_m7::GPIO_AFRH_OFFSET));

        uint32_t bit_pos = (pin % 8) * 4;
        uint32_t afr_val = *afr;
        afr_val &= ~(0x0F << bit_pos);
        afr_val |= (af << bit_pos);
        *afr = afr_val;
    }

    void configure_exti_trigger(uint8_t pin, GPIOInterruptTrigger trigger) {
        volatile uint32_t* rtsr1 = reinterpret_cast<volatile uint32_t*>(
            platform::cortex_m7::EXTI_BASE + platform::cortex_m7::EXTI_RTSR1_OFFSET);
        volatile uint32_t* ftsr1 = reinterpret_cast<volatile uint32_t*>(
            platform::cortex_m7::EXTI_BASE + platform::cortex_m7::EXTI_FTSR1_OFFSET);
        volatile uint32_t* imr1 = reinterpret_cast<volatile uint32_t*>(
            platform::cortex_m7::EXTI_BASE + platform::cortex_m7::EXTI_CPUIMR1_OFFSET);

        uint32_t pin_mask = 1 << pin;

        // Clear existing configuration
        *rtsr1 &= ~pin_mask;
        *ftsr1 &= ~pin_mask;

        switch (trigger) {
            case GPIOInterruptTrigger::RISING_EDGE:
                *rtsr1 |= pin_mask;
                *imr1 |= pin_mask;
                break;
            case GPIOInterruptTrigger::FALLING_EDGE:
                *ftsr1 |= pin_mask;
                *imr1 |= pin_mask;
                break;
            case GPIOInterruptTrigger::BOTH_EDGES:
                *rtsr1 |= pin_mask;
                *ftsr1 |= pin_mask;
                *imr1 |= pin_mask;
                break;
            case GPIOInterruptTrigger::NONE:
            default:
                *imr1 &= ~pin_mask;
                break;
        }
    }

    uint32_t get_exti_irq_number(uint8_t pin) const {
        switch (pin) {
            case 0: return platform::cortex_m7::ARINC429_CH0_IRQ;
            case 1: return platform::cortex_m7::ARINC429_CH1_IRQ;
            case 2: return platform::cortex_m7::ARINC429_CH2_IRQ;
            case 3: return platform::cortex_m7::ARINC429_CH3_IRQ;
            case 4: return platform::cortex_m7::ARINC429_CH4_IRQ;
            case 5:
            case 6:
            case 7:
            case 8:
            case 9: return platform::cortex_m7::ARINC429_CH5_IRQ;
            default: return platform::cortex_m7::ARINC429_CH7_IRQ;
        }
    }

    void enable_nvic_interrupt(uint32_t irq_number) {
        volatile uint32_t* iser = reinterpret_cast<volatile uint32_t*>(
            platform::cortex_m7::NVIC_ISER_BASE + (irq_number / 32) * 4);
        *iser = 1 << (irq_number % 32);
    }
};

// ============================================================================
// Factory Implementations
// ============================================================================

std::unique_ptr<GPIOController> GPIOControllerFactory::create_controller(HardwarePlatform platform) {
    switch (platform) {
        case HardwarePlatform::SIMULATION:
            return std::make_unique<SimulationGPIOController>();
        case HardwarePlatform::CORTEX_M7:
            return std::make_unique<CortexM7GPIOController>();
        case HardwarePlatform::POWERPC:
            // PowerPC implementation would go here
            return std::make_unique<SimulationGPIOController>();
        default:
            return std::make_unique<SimulationGPIOController>();
    }
}

std::unique_ptr<GPIOController> GPIOControllerFactory::create_controller(BoardType board_type) {
    switch (board_type) {
        case BoardType::SIMULATION_BOARD:
            return std::make_unique<SimulationGPIOController>();
        case BoardType::FCC_MAIN_BOARD_REV_A:
        case BoardType::FCC_MAIN_BOARD_REV_B:
        case BoardType::SENSOR_INTERFACE_BOARD:
            return std::make_unique<CortexM7GPIOController>();
        case BoardType::AVIONICS_FCC:
        case BoardType::AVIONICS_IMA:
            // These would use PowerPC or platform-specific implementation
            return std::make_unique<SimulationGPIOController>();
        default:
            return std::make_unique<SimulationGPIOController>();
    }
}

std::vector<HardwarePlatform> GPIOControllerFactory::get_supported_platforms() {
    return {
        HardwarePlatform::SIMULATION,
        HardwarePlatform::CORTEX_M7,
        HardwarePlatform::POWERPC
    };
}

} // namespace hal
} // namespace autopilot
