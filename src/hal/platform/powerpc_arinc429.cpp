// PowerPC Platform-Specific ARINC 429 Implementation
// DO-254 Level A/B Hardware Abstraction per SR-SIF-03, CR-HW-01, CR-HW-02, CR-HW-03
// Requirement References: IR-FCC-01, IR-SIF-01, IR-SIF-02, PR-FCC-01, PR-FCC-02
// Target: NXP QorIQ P2020, MPC8548, or similar avionics-grade PowerPC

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
namespace powerpc {

// ============================================================================
// Compliance Logging for DO-254 Traceability
// ============================================================================

static void log_init_event(const std::string& transceiver, uint32_t channel,
                          const std::string& event, HALResult result) {
    std::ofstream log_file("arinc429_powerpc_init.log", std::ios::app);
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
// PowerPC GPIO Controller Implementation
// ============================================================================

class PowerPCGPIOController : public GPIOController {
public:
    PowerPCGPIOController() = default;

    ~PowerPCGPIOController() override {
        if (initialized_) {
            shutdown();
        }
    }

    HALResult initialize() override {
        if (initialized_) {
            return HALResult::ERROR_ALREADY_INITIALIZED;
        }

        // Initialize GPIO registers
        gpio1_base_ = reinterpret_cast<volatile uint32_t*>(GPIO1_BASE);
        gpio2_base_ = reinterpret_cast<volatile uint32_t*>(GPIO2_BASE);

        // Configure default directions (all inputs)
        gpio1_base_[GPIO_GPDIR_OFFSET / 4] = 0;
        gpio2_base_[GPIO_GPDIR_OFFSET / 4] = 0;

        // Disable open drain
        gpio1_base_[GPIO_GPODR_OFFSET / 4] = 0;
        gpio2_base_[GPIO_GPODR_OFFSET / 4] = 0;

        // Clear interrupt events
        gpio1_base_[GPIO_GPIER_OFFSET / 4] = 0xFFFFFFFF;
        gpio2_base_[GPIO_GPIER_OFFSET / 4] = 0xFFFFFFFF;

        // Initialize MPIC for GPIO interrupts
        initialize_mpic();

        initialized_ = true;
        log_init_event("PowerPCGPIO", 0, "Initialized", HALResult::SUCCESS);

        return HALResult::SUCCESS;
    }

    HALResult shutdown() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        // Disable all GPIO interrupts
        gpio1_base_[GPIO_GPIMR_OFFSET / 4] = 0;
        gpio2_base_[GPIO_GPIMR_OFFSET / 4] = 0;

        // Clear all callbacks
        interrupt_callbacks_.clear();

        initialized_ = false;
        log_init_event("PowerPCGPIO", 0, "Shutdown", HALResult::SUCCESS);

        return HALResult::SUCCESS;
    }

    HALResult reset() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        // Reset to default state
        gpio1_base_[GPIO_GPDIR_OFFSET / 4] = 0;
        gpio2_base_[GPIO_GPDIR_OFFSET / 4] = 0;
        gpio1_base_[GPIO_GPODR_OFFSET / 4] = 0;
        gpio2_base_[GPIO_GPODR_OFFSET / 4] = 0;

        // Clear pending interrupts
        gpio1_base_[GPIO_GPIER_OFFSET / 4] = 0xFFFFFFFF;
        gpio2_base_[GPIO_GPIER_OFFSET / 4] = 0xFFFFFFFF;

        for (auto& stats : port_statistics_) {
            stats = GPIOPortStatistics{};
        }

        log_init_event("PowerPCGPIO", 0, "Reset", HALResult::SUCCESS);

        return HALResult::SUCCESS;
    }

    HALResult configure_pin(const GPIOPinConfig& config) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        // Map port to GPIO register
        volatile uint32_t* gpio_base = get_gpio_base(config.port);
        if (gpio_base == nullptr) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        uint8_t pin = config.pin_number;
        if (pin >= 32) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        uint32_t pin_mask = 1U << (31 - pin);  // PowerPC GPIO is big-endian

        // Configure direction
        uint32_t dir_reg = gpio_base[GPIO_GPDIR_OFFSET / 4];
        if (config.direction == GPIODirection::OUTPUT) {
            dir_reg |= pin_mask;
        } else {
            dir_reg &= ~pin_mask;
        }
        gpio_base[GPIO_GPDIR_OFFSET / 4] = dir_reg;

        // Configure open drain
        uint32_t odr_reg = gpio_base[GPIO_GPODR_OFFSET / 4];
        if (config.output_type == GPIOOutputType::OPEN_DRAIN) {
            odr_reg |= pin_mask;
        } else {
            odr_reg &= ~pin_mask;
        }
        gpio_base[GPIO_GPODR_OFFSET / 4] = odr_reg;

        // Set initial output state
        if (config.direction == GPIODirection::OUTPUT) {
            uint32_t dat_reg = gpio_base[GPIO_GPDAT_OFFSET / 4];
            if (config.initial_output_state) {
                dat_reg |= pin_mask;
            } else {
                dat_reg &= ~pin_mask;
            }
            gpio_base[GPIO_GPDAT_OFFSET / 4] = dat_reg;
        }

        // Store configuration
        size_t port_idx = static_cast<size_t>(config.port);
        pin_configs_[port_idx][pin] = config;
        pin_configured_[port_idx] |= (1 << pin);

        log_init_event("PowerPCGPIO", port_idx, "Pin " + std::to_string(pin) + " configured",
                      HALResult::SUCCESS);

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
        if (port_idx >= MAX_PORTS || pin >= 32) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        config = pin_configs_[port_idx][pin];
        return HALResult::SUCCESS;
    }

    HALResult set_pin(GPIOPort port, uint8_t pin, bool level) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        volatile uint32_t* gpio_base = get_gpio_base(port);
        if (gpio_base == nullptr || pin >= 32) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        uint32_t pin_mask = 1U << (31 - pin);
        uint32_t dat_reg = gpio_base[GPIO_GPDAT_OFFSET / 4];

        if (level) {
            dat_reg |= pin_mask;
        } else {
            dat_reg &= ~pin_mask;
        }

        gpio_base[GPIO_GPDAT_OFFSET / 4] = dat_reg;

        // Memory barrier for PowerPC
        asm volatile("sync" ::: "memory");

        return HALResult::SUCCESS;
    }

    HALResult get_pin(GPIOPort port, uint8_t pin, bool& level) const override {
        volatile uint32_t* gpio_base = get_gpio_base(port);
        if (gpio_base == nullptr || pin >= 32) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        uint32_t pin_mask = 1U << (31 - pin);
        uint32_t dat_reg = gpio_base[GPIO_GPDAT_OFFSET / 4];

        level = (dat_reg & pin_mask) != 0;

        return HALResult::SUCCESS;
    }

    HALResult toggle_pin(GPIOPort port, uint8_t pin) override {
        bool level;
        auto result = get_pin(port, pin, level);
        if (result != HALResult::SUCCESS) {
            return result;
        }
        return set_pin(port, pin, !level);
    }

    HALResult write_port(GPIOPort port, uint16_t value, uint16_t mask) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        volatile uint32_t* gpio_base = get_gpio_base(port);
        if (gpio_base == nullptr) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        // PowerPC GPIO uses big-endian bit ordering
        uint32_t dat_reg = gpio_base[GPIO_GPDAT_OFFSET / 4];

        for (int i = 0; i < 16; ++i) {
            if (mask & (1 << i)) {
                uint32_t pin_mask = 1U << (31 - i);
                if (value & (1 << i)) {
                    dat_reg |= pin_mask;
                } else {
                    dat_reg &= ~pin_mask;
                }
            }
        }

        gpio_base[GPIO_GPDAT_OFFSET / 4] = dat_reg;
        asm volatile("sync" ::: "memory");

        return HALResult::SUCCESS;
    }

    HALResult read_port(GPIOPort port, uint16_t& value) const override {
        volatile uint32_t* gpio_base = get_gpio_base(port);
        if (gpio_base == nullptr) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        uint32_t dat_reg = gpio_base[GPIO_GPDAT_OFFSET / 4];

        // Convert big-endian to little-endian for return value
        value = 0;
        for (int i = 0; i < 16; ++i) {
            if (dat_reg & (1U << (31 - i))) {
                value |= (1 << i);
            }
        }

        return HALResult::SUCCESS;
    }

    HALResult enable_interrupt(GPIOPort port, uint8_t pin,
                              GPIOInterruptTrigger trigger,
                              GPIOInterruptCallback callback) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        volatile uint32_t* gpio_base = get_gpio_base(port);
        if (gpio_base == nullptr || pin >= 32) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        uint32_t pin_mask = 1U << (31 - pin);

        // Configure interrupt control register
        uint32_t icr_reg = gpio_base[GPIO_GPICR_OFFSET / 4];

        // ICR bits: 00 = active high level, 01 = active low level,
        //           10 = rising edge, 11 = falling edge
        uint32_t icr_shift = (31 - pin) * 2;
        uint32_t icr_mask = 0x03 << icr_shift;
        uint32_t icr_val;

        switch (trigger) {
            case GPIOInterruptTrigger::RISING_EDGE:
                icr_val = 0x02;
                break;
            case GPIOInterruptTrigger::FALLING_EDGE:
                icr_val = 0x03;
                break;
            case GPIOInterruptTrigger::LEVEL_HIGH:
                icr_val = 0x00;
                break;
            case GPIOInterruptTrigger::LEVEL_LOW:
                icr_val = 0x01;
                break;
            default:
                return HALResult::ERROR_INVALID_PARAMETER;
        }

        icr_reg = (icr_reg & ~icr_mask) | (icr_val << icr_shift);
        gpio_base[GPIO_GPICR_OFFSET / 4] = icr_reg;

        // Enable interrupt mask
        uint32_t imr_reg = gpio_base[GPIO_GPIMR_OFFSET / 4];
        imr_reg |= pin_mask;
        gpio_base[GPIO_GPIMR_OFFSET / 4] = imr_reg;

        // Store callback
        uint32_t key = (static_cast<uint32_t>(port) << 8) | pin;
        interrupt_callbacks_[key] = callback;

        // Configure MPIC external interrupt
        configure_mpic_interrupt(port, pin);

        return HALResult::SUCCESS;
    }

    HALResult disable_interrupt(GPIOPort port, uint8_t pin) override {
        volatile uint32_t* gpio_base = get_gpio_base(port);
        if (gpio_base == nullptr || pin >= 32) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        uint32_t pin_mask = 1U << (31 - pin);

        // Disable interrupt mask
        uint32_t imr_reg = gpio_base[GPIO_GPIMR_OFFSET / 4];
        imr_reg &= ~pin_mask;
        gpio_base[GPIO_GPIMR_OFFSET / 4] = imr_reg;

        // Clear pending interrupt
        gpio_base[GPIO_GPIER_OFFSET / 4] = pin_mask;

        // Remove callback
        uint32_t key = (static_cast<uint32_t>(port) << 8) | pin;
        interrupt_callbacks_.erase(key);

        return HALResult::SUCCESS;
    }

    HALResult clear_interrupt(GPIOPort port, uint8_t pin) override {
        volatile uint32_t* gpio_base = get_gpio_base(port);
        if (gpio_base == nullptr || pin >= 32) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        uint32_t pin_mask = 1U << (31 - pin);
        gpio_base[GPIO_GPIER_OFFSET / 4] = pin_mask;  // Write 1 to clear

        return HALResult::SUCCESS;
    }

    bool is_interrupt_pending(GPIOPort port, uint8_t pin) const override {
        volatile uint32_t* gpio_base = get_gpio_base(port);
        if (gpio_base == nullptr || pin >= 32) {
            return false;
        }

        uint32_t pin_mask = 1U << (31 - pin);
        return (gpio_base[GPIO_GPIER_OFFSET / 4] & pin_mask) != 0;
    }

    GPIOPinState get_pin_state(GPIOPort port, uint8_t pin) const override {
        GPIOPinState state{};
        size_t port_idx = static_cast<size_t>(port);

        if (port_idx >= MAX_PORTS || pin >= 32) {
            return state;
        }

        state.configured = (pin_configured_[port_idx] & (1 << pin)) != 0;

        bool level;
        if (get_pin(port, pin, level) == HALResult::SUCCESS) {
            state.input_level = level;
            state.output_level = level;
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
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        log_init_event("PowerPCGPIO", 0, "Performing BIT", HALResult::SUCCESS);

        // Test GPIO register accessibility
        uint32_t test_pattern = 0x5A5A5A5A;
        uint32_t original_dir1 = gpio1_base_[GPIO_GPDIR_OFFSET / 4];

        gpio1_base_[GPIO_GPDIR_OFFSET / 4] = test_pattern;
        asm volatile("sync" ::: "memory");
        uint32_t readback = gpio1_base_[GPIO_GPDIR_OFFSET / 4];

        gpio1_base_[GPIO_GPDIR_OFFSET / 4] = original_dir1;
        asm volatile("sync" ::: "memory");

        if (readback != test_pattern) {
            log_init_event("PowerPCGPIO", 0, "BIT failed: register test",
                          HALResult::ERROR_SELF_TEST_FAILED);
            return HALResult::ERROR_SELF_TEST_FAILED;
        }

        log_init_event("PowerPCGPIO", 0, "BIT passed", HALResult::SUCCESS);
        return HALResult::SUCCESS;
    }

    HALResult perform_pin_loopback_test(GPIOPort port, uint8_t output_pin,
                                        uint8_t input_pin) override {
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
        if (port_idx >= MAX_PORTS || pin >= 32) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        pin_locks_[port_idx] |= (1 << pin);
        return HALResult::SUCCESS;
    }

    HALResult unlock_pin_configuration(GPIOPort port, uint8_t pin) override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= 32) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        pin_locks_[port_idx] &= ~(1 << pin);
        return HALResult::SUCCESS;
    }

    bool is_pin_locked(GPIOPort port, uint8_t pin) const override {
        size_t port_idx = static_cast<size_t>(port);
        if (port_idx >= MAX_PORTS || pin >= 32) {
            return false;
        }
        return (pin_locks_[port_idx] & (1 << pin)) != 0;
    }

private:
    static constexpr size_t MAX_PORTS = 2;  // GPIO1 and GPIO2 on PowerPC

    bool initialized_{false};
    volatile uint32_t* gpio1_base_{nullptr};
    volatile uint32_t* gpio2_base_{nullptr};
    volatile uint32_t* mpic_base_{nullptr};

    std::array<uint32_t, MAX_PORTS> pin_configured_{};
    std::array<uint32_t, MAX_PORTS> pin_locks_{};
    std::array<std::array<GPIOPinConfig, 32>, MAX_PORTS> pin_configs_;
    std::array<GPIOPortStatistics, MAX_PORTS> port_statistics_;
    std::map<uint32_t, GPIOInterruptCallback> interrupt_callbacks_;

    volatile uint32_t* get_gpio_base(GPIOPort port) const {
        switch (port) {
            case GPIOPort::PORT_A:
                return gpio1_base_;
            case GPIOPort::PORT_B:
                return gpio2_base_;
            default:
                return nullptr;
        }
    }

    void initialize_mpic() {
        mpic_base_ = reinterpret_cast<volatile uint32_t*>(MPIC_BASE);

        // Configure MPIC global configuration
        volatile uint32_t* gcr = mpic_base_ + (MPIC_GCR_OFFSET / 4);
        *gcr = 0x20000000;  // Mixed mode, reset bit clear

        // Set spurious vector
        volatile uint32_t* svr = mpic_base_ + (MPIC_SVR_OFFSET / 4);
        *svr = 0xFF;  // Spurious vector number

        asm volatile("sync" ::: "memory");
    }

    void configure_mpic_interrupt(GPIOPort port, uint8_t pin) {
        // Map GPIO port/pin to external interrupt number
        uint32_t ext_int = (static_cast<uint32_t>(port) * 32) + pin;
        if (ext_int >= ARINC429_IRQ_COUNT) {
            ext_int = ext_int % ARINC429_IRQ_COUNT;
        }

        // Configure external interrupt vector/priority register
        volatile uint32_t* eivpr = mpic_base_ + ((MPIC_EIVPR_BASE + ext_int * 0x20) / 4);

        // Priority 12 (high), vector number based on ext_int
        uint32_t eivpr_val = (PowerPC_MPIC_Config::PRIORITY_HIGH << 16) |
                            (0x80 + ext_int);  // Vector number
        *eivpr = eivpr_val;

        // Configure destination (CPU 0)
        volatile uint32_t* eidr = mpic_base_ + ((MPIC_EIDR_BASE + ext_int * 0x20) / 4);
        *eidr = 0x01;  // Route to CPU 0

        asm volatile("sync" ::: "memory");
    }
};

// ============================================================================
// HOLT HI-3593 PowerPC Specific Implementation
// ============================================================================

class HI3593_PowerPC_Initializer {
public:
    explicit HI3593_PowerPC_Initializer(uint32_t channel_id)
        : channel_id_(channel_id) {}

    HALResult configure_gpio_pins(GPIOController& gpio_controller) {
        std::vector<GPIOPinConfig> configs;

        // Reset signal (GPIO1)
        GPIOPinConfig reset;
        reset.port = GPIOPort::PORT_A;  // Maps to GPIO1
        reset.pin_number = HI3593_PowerPC_GPIO::RESET_PIN + channel_id_;
        reset.direction = GPIODirection::OUTPUT;
        reset.mode = GPIOMode::OUTPUT;
        reset.output_type = GPIOOutputType::PUSH_PULL;
        reset.initial_output_state = false;
        reset.name = "HI3593_RESET_CH" + std::to_string(channel_id_);
        configs.push_back(reset);

        // Enable signal (GPIO1)
        GPIOPinConfig enable;
        enable.port = GPIOPort::PORT_A;
        enable.pin_number = HI3593_PowerPC_GPIO::ENABLE_PIN + channel_id_;
        enable.direction = GPIODirection::OUTPUT;
        enable.mode = GPIOMode::OUTPUT;
        enable.initial_output_state = false;
        enable.name = "HI3593_ENABLE_CH" + std::to_string(channel_id_);
        configs.push_back(enable);

        // Chip Select (GPIO1)
        GPIOPinConfig cs;
        cs.port = GPIOPort::PORT_A;
        cs.pin_number = HI3593_PowerPC_GPIO::CS_PIN + channel_id_;
        cs.direction = GPIODirection::OUTPUT;
        cs.mode = GPIOMode::OUTPUT;
        cs.initial_output_state = true;  // Deselected
        cs.name = "HI3593_CS_CH" + std::to_string(channel_id_);
        configs.push_back(cs);

        // TX Enable (GPIO1)
        GPIOPinConfig tx_en;
        tx_en.port = GPIOPort::PORT_A;
        tx_en.pin_number = HI3593_PowerPC_GPIO::TX_ENABLE_PIN + channel_id_;
        tx_en.direction = GPIODirection::OUTPUT;
        tx_en.mode = GPIOMode::OUTPUT;
        tx_en.initial_output_state = false;
        tx_en.name = "HI3593_TX_EN_CH" + std::to_string(channel_id_);
        configs.push_back(tx_en);

        // RX Enable (GPIO1)
        GPIOPinConfig rx_en;
        rx_en.port = GPIOPort::PORT_A;
        rx_en.pin_number = HI3593_PowerPC_GPIO::RX_ENABLE_PIN + channel_id_;
        rx_en.direction = GPIODirection::OUTPUT;
        rx_en.mode = GPIOMode::OUTPUT;
        rx_en.initial_output_state = false;
        rx_en.name = "HI3593_RX_EN_CH" + std::to_string(channel_id_);
        configs.push_back(rx_en);

        // Interrupt (GPIO2)
        GPIOPinConfig int_pin;
        int_pin.port = GPIOPort::PORT_B;  // Maps to GPIO2
        int_pin.pin_number = HI3593_PowerPC_GPIO::INT_PIN + channel_id_;
        int_pin.direction = GPIODirection::INPUT;
        int_pin.mode = GPIOMode::INPUT;
        int_pin.pull = GPIOPull::PULL_UP;
        int_pin.schmitt_trigger_enable = true;
        int_pin.interrupt_trigger = GPIOInterruptTrigger::FALLING_EDGE;
        int_pin.name = "HI3593_INT_CH" + std::to_string(channel_id_);
        configs.push_back(int_pin);

        // TX Ready status (GPIO2)
        GPIOPinConfig tx_ready;
        tx_ready.port = GPIOPort::PORT_B;
        tx_ready.pin_number = HI3593_PowerPC_GPIO::TX_READY_PIN + channel_id_;
        tx_ready.direction = GPIODirection::INPUT;
        tx_ready.mode = GPIOMode::INPUT;
        tx_ready.name = "HI3593_TX_READY_CH" + std::to_string(channel_id_);
        configs.push_back(tx_ready);

        // RX1 Ready status (GPIO2)
        GPIOPinConfig rx1_ready;
        rx1_ready.port = GPIOPort::PORT_B;
        rx1_ready.pin_number = HI3593_PowerPC_GPIO::RX1_READY_PIN + channel_id_;
        rx1_ready.direction = GPIODirection::INPUT;
        rx1_ready.mode = GPIOMode::INPUT;
        rx1_ready.name = "HI3593_RX1_READY_CH" + std::to_string(channel_id_);
        configs.push_back(rx1_ready);

        // RX2 Ready status (GPIO2)
        GPIOPinConfig rx2_ready;
        rx2_ready.port = GPIOPort::PORT_B;
        rx2_ready.pin_number = HI3593_PowerPC_GPIO::RX2_READY_PIN + channel_id_;
        rx2_ready.direction = GPIODirection::INPUT;
        rx2_ready.mode = GPIOMode::INPUT;
        rx2_ready.name = "HI3593_RX2_READY_CH" + std::to_string(channel_id_);
        configs.push_back(rx2_ready);

        // Error status (GPIO2)
        GPIOPinConfig error;
        error.port = GPIOPort::PORT_B;
        error.pin_number = HI3593_PowerPC_GPIO::ERROR_PIN + channel_id_;
        error.direction = GPIODirection::INPUT;
        error.mode = GPIOMode::INPUT;
        error.name = "HI3593_ERROR_CH" + std::to_string(channel_id_);
        configs.push_back(error);

        auto result = gpio_controller.configure_pins(configs);
        log_init_event("HI3593_PPC", channel_id_, "GPIO configuration", result);

        return result;
    }

    HALResult execute_power_on_sequence(GPIOController& gpio_controller,
                                        uintptr_t base_address) {
        log_init_event("HI3593_PPC", channel_id_, "Starting power-on sequence",
                      HALResult::SUCCESS);

        // Step 1: Assert reset
        gpio_controller.set_pin(GPIOPort::PORT_A,
                               HI3593_PowerPC_GPIO::RESET_PIN + channel_id_, false);
        std::this_thread::sleep_for(std::chrono::microseconds(
            init_sequences::hi3593::RESET_PULSE_WIDTH_US));

        // Step 2: Deselect chip
        gpio_controller.set_pin(GPIOPort::PORT_A,
                               HI3593_PowerPC_GPIO::CS_PIN + channel_id_, true);

        // Step 3: Wait for power stabilization
        std::this_thread::sleep_for(std::chrono::microseconds(
            init_sequences::hi3593::POWER_UP_DELAY_US));

        // Step 4: Release reset
        gpio_controller.set_pin(GPIOPort::PORT_A,
                               HI3593_PowerPC_GPIO::RESET_PIN + channel_id_, true);

        // Step 5: Wait for reset recovery
        std::this_thread::sleep_for(std::chrono::microseconds(
            init_sequences::hi3593::RESET_RECOVERY_US));

        // Step 6: Configure via eSPI interface
        HALResult result = configure_via_espi(base_address);
        if (result != HALResult::SUCCESS) {
            return result;
        }

        // Step 7: Enable device
        gpio_controller.set_pin(GPIOPort::PORT_A,
                               HI3593_PowerPC_GPIO::ENABLE_PIN + channel_id_, true);

        log_init_event("HI3593_PPC", channel_id_, "Power-on sequence complete",
                      HALResult::SUCCESS);

        return HALResult::SUCCESS;
    }

    HALResult configure_interrupt_controller(GPIOController& gpio_controller,
                                            ARINC429InterruptCallback callback) {
        // Configure MPIC for external interrupt
        volatile uint32_t* mpic_base = reinterpret_cast<volatile uint32_t*>(MPIC_BASE);

        uint32_t ext_int = channel_id_ % ARINC429_IRQ_COUNT;

        // Set priority and vector
        volatile uint32_t* eivpr = mpic_base + ((MPIC_EIVPR_BASE + ext_int * 0x20) / 4);
        *eivpr = (PowerPC_MPIC_Config::PRIORITY_HIGH << 16) | (0x80 + ext_int);

        // Route to CPU 0
        volatile uint32_t* eidr = mpic_base + ((MPIC_EIDR_BASE + ext_int * 0x20) / 4);
        *eidr = 0x01;

        // Memory barrier
        asm volatile("sync" ::: "memory");

        // Configure GPIO interrupt
        auto gpio_callback = [this, callback](GPIOPort port, uint8_t pin, bool level) {
            callback(channel_id_, 0);
        };

        auto result = gpio_controller.enable_interrupt(
            GPIOPort::PORT_B,
            HI3593_PowerPC_GPIO::INT_PIN + channel_id_,
            GPIOInterruptTrigger::FALLING_EDGE,
            gpio_callback);

        log_init_event("HI3593_PPC", channel_id_, "Interrupt configuration", result);

        return result;
    }

private:
    uint32_t channel_id_;

    HALResult configure_via_espi(uintptr_t base_address) {
        // Configure eSPI controller for HI-3593 communication
        volatile uint32_t* espi_base = reinterpret_cast<volatile uint32_t*>(ESPI_BASE);

        // Set eSPI mode: Master, CPOL=0, CPHA=0, MSB first
        espi_base[ESPI_MODE_REG / 4] = 0x80000000;  // Enable, master mode

        // Configure chip select mode
        espi_base[ESPI_CSMODE_REG / 4] = 0x00100000 |  // 8-bit character length
                                        0x00000010;    // CS active low

        // Memory barrier
        asm volatile("sync" ::: "memory");

        return HALResult::SUCCESS;
    }
};

// ============================================================================
// eLBC Configuration for Memory-Mapped ARINC 429 Transceivers
// ============================================================================

class eLBCConfigurator {
public:
    static HALResult configure_chip_select(uint32_t cs_number, uintptr_t base_address,
                                          uint32_t size) {
        if (cs_number > 7) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        volatile uint32_t* elbc = reinterpret_cast<volatile uint32_t*>(ELBC_BASE);

        // Calculate BR (Base Register) value
        // Bits 31:17 = Base Address
        // Bits 10:8 = Machine Select (GPCM = 000)
        // Bit 0 = Valid
        uint32_t br_offset = (ELBC_BR_BASE + cs_number * 8) / 4;
        uint32_t br_val = (base_address & 0xFFFF8000) | 0x01;  // GPCM, Valid
        elbc[br_offset] = br_val;

        // Calculate OR (Option Register) value
        // Bits 31:17 = Address Mask
        // Bits 15:12 = CSNT (Chip select negation time)
        // Bits 11:10 = ACS (Address to chip select setup)
        // Bits 7:4 = TRLX (Timing relaxed)
        // Bit 0 = EHTR (Extended hold time)
        uint32_t or_offset = (ELBC_OR_BASE + cs_number * 8) / 4;
        uint32_t addr_mask = ~(size - 1) & 0xFFFF8000;
        uint32_t or_val = addr_mask | 0x0FF7;  // Conservative timing
        elbc[or_offset] = or_val;

        // Memory barrier
        asm volatile("sync" ::: "memory");

        return HALResult::SUCCESS;
    }

    static HALResult configure_timing(uint32_t system_clock_mhz) {
        volatile uint32_t* elbc = reinterpret_cast<volatile uint32_t*>(ELBC_BASE);

        // Configure LBC Clock Ratio Register
        // For 100 MHz system clock, use 4:1 ratio for 25 MHz LBC clock
        uint32_t lcrr_val = 0x80000004;  // Enable clock, divide by 4
        elbc[ELBC_LCRR / 4] = lcrr_val;

        // Configure LBC Configuration Register
        // Enable buffer mode, external arbiter if needed
        uint32_t lbcr_val = 0x00000000;
        elbc[ELBC_LBCR / 4] = lbcr_val;

        asm volatile("sync" ::: "memory");

        return HALResult::SUCCESS;
    }
};

// ============================================================================
// PowerPC Platform Configuration Factory Implementation
// ============================================================================

ARINC429PlatformConfig create_powerpc_config(
    ARINC429HAL::HardwareConfig::TransceiverType transceiver_type,
    uint32_t channel_id) {

    ARINC429PlatformConfig config;

    config.transceiver_type = transceiver_type;
    config.platform_name = "PowerPC e500";
    config.board_type = BoardType::AVIONICS_FCC;

    // Set base address via eLBC mapping
    if (channel_id < 4) {
        config.base_address = ARINC429_CH0_BASE + channel_id * 0x100000;
    } else {
        config.base_address = ARINC429_CH4_BASE + (channel_id - 4) * 0x100000;
    }

    config.address_space_size = 0x1000;

    // Configure interrupt
    config.interrupt_config.irq_number = ARINC429_IRQ_BASE + (channel_id % ARINC429_IRQ_COUNT);
    config.interrupt_config.priority = InterruptPriority::HIGH;
    config.interrupt_config.edge_triggered = true;
    config.interrupt_config.active_low = true;
    config.interrupt_config.preemption_priority = PowerPC_MPIC_Config::PRIORITY_HIGH;
    config.interrupt_config.max_latency_us = POWERPC_INT_LATENCY_US;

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

    // Timing constraints
    config.max_cycle_time_us = POWERPC_CYCLE_TIME_US;
    config.max_latency_us = POWERPC_MAX_LATENCY_US;

    // Environmental specifications (extended for avionics)
    config.min_operating_temp_c = -55.0f;
    config.max_operating_temp_c = 85.0f;
    config.min_storage_temp_c = -65.0f;
    config.max_storage_temp_c = 150.0f;

    return config;
}

// Generate compliance report for PowerPC platform
std::string generate_powerpc_compliance_report(const ARINC429PlatformConfig& config) {
    std::stringstream ss;

    ss << "DO-254 PowerPC Platform Compliance Report\n";
    ss << "==========================================\n\n";

    ss << "Platform: " << config.platform_name << "\n";
    ss << "Hardware DAL: " << config.hardware_design_assurance_level << "\n\n";

    ss << "Memory-Mapped Configuration (eLBC):\n";
    ss << "  Base Address: 0x" << std::hex << config.base_address << std::dec << "\n";
    ss << "  Address Space: " << config.address_space_size << " bytes\n\n";

    ss << "Interrupt Controller (MPIC):\n";
    ss << "  IRQ Number: " << config.interrupt_config.irq_number << "\n";
    ss << "  Priority: " << config.interrupt_config.preemption_priority << "\n";
    ss << "  Max Latency: " << config.interrupt_config.max_latency_us << " us\n\n";

    ss << "Timing Compliance:\n";
    ss << "  Max Cycle Time: " << config.max_cycle_time_us << " us ";
    ss << (config.max_cycle_time_us <= 20000 ? "[PASS]" : "[FAIL]") << "\n";
    ss << "  Max Latency: " << config.max_latency_us << " us ";
    ss << (config.max_latency_us <= 40000 ? "[PASS]" : "[FAIL]") << "\n\n";

    ss << "Built-In Test Support:\n";
    ss << "  PBIT: " << (config.pbit_support ? "Yes" : "No") << "\n";
    ss << "  CBIT: " << (config.cbit_support ? "Yes" : "No") << "\n";
    ss << "  IBIT: " << (config.ibit_support ? "Yes" : "No") << "\n";

    return ss.str();
}

} // namespace powerpc
} // namespace platform
} // namespace hal
} // namespace autopilot
