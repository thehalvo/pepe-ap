#pragma once

#include "../hal_base.h"
#include "../hardware_timer.h"
#include "../interrupt_controller.h"
#include "../dma_controller.h"
#include "../memory_protection.h"
#include "../stick_shaker_motor_hal.h"
#include <functional>
#include <memory>

namespace ap { class RTOSFactoryInterface; }

namespace autopilot {
namespace hal {
namespace platform {

struct RuntimeMemoryRange {
    uintptr_t base_address = 0;
    size_t size = 0;
    // Boards with address translation must map the complete contiguous allocation.
    // A zero result means unmapped. Directly addressed memory uses the default.
    std::function<uintptr_t(uintptr_t, size_t)> to_mpu_address{};
};

struct FCCMemoryProtectionLayout {
    bool physical_hardware = false;
    RuntimeMemoryRange executable_code;
    RuntimeMemoryRange stack_guard;
    RuntimeMemoryRange peripheral_registers;
    RuntimeMemoryRange writable_fcc_payloads;
    RuntimeMemoryRange read_only_configuration_payloads;
};

class PlatformHAL : public HALBase {
public:
    enum class PowerMode {
        NORMAL,
        SLEEP,
        DEEP_SLEEP,
        STANDBY,
        SHUTDOWN
    };

    enum class ResetReason {
        POWER_ON,
        EXTERNAL_RESET,
        WATCHDOG,
        SOFTWARE,
        BROWNOUT,
        LOCKUP,
        UNKNOWN
    };

    virtual ~PlatformHAL() = default;

    virtual std::shared_ptr<HardwareTimer> get_timer(TimerChannel channel) = 0;
    virtual std::shared_ptr<SystemClock> get_system_clock() = 0;
    virtual std::shared_ptr<HighResolutionTimer> get_high_resolution_timer() = 0;
    
    virtual std::shared_ptr<InterruptController> get_interrupt_controller() = 0;
    virtual std::shared_ptr<DMAController> get_dma_controller() = 0;
    
    virtual std::shared_ptr<MemoryProtectionUnit> get_mpu() = 0;
    virtual std::shared_ptr<StackProtection> get_stack_protection() = 0;
    virtual std::shared_ptr<HeapProtection> get_heap_protection() = 0;

    // The integrated aircraft runtime must use the board's protected task services.
    virtual std::shared_ptr<ap::RTOSFactoryInterface> get_rtos_factory() {
        return nullptr;
    }

    // The board supplies the motor, vibration input and matching register map.
    virtual std::unique_ptr<StickShakerMotorHAL> create_stick_shaker_motor(
        StickShakerMotorConfig&) {
        return nullptr;
    }

    virtual bool get_fcc_memory_protection_layout(
        FCCMemoryProtectionLayout& layout) const {
        layout = FCCMemoryProtectionLayout{};
        return false;
    }
    
    virtual HALResult configure_clock_tree(uint32_t system_clock_hz) = 0;
    virtual uint32_t get_system_clock_frequency() const = 0;
    virtual uint32_t get_peripheral_clock_frequency() const = 0;
    
    virtual HALResult enable_cache() = 0;
    virtual HALResult disable_cache() = 0;
    virtual HALResult flush_cache() = 0;
    virtual HALResult invalidate_cache() = 0;
    
    virtual HALResult configure_power_mode(PowerMode mode) = 0;
    virtual PowerMode get_current_power_mode() const = 0;
    
    virtual HALResult trigger_system_reset() = 0;
    virtual ResetReason get_reset_reason() const = 0;
    
    virtual uint32_t get_unique_device_id() const = 0;
    virtual uint32_t get_flash_size() const = 0;
    virtual uint32_t get_ram_size() const = 0;
    
};

class PlatformHALProviderRegistry {
public:
    static bool install(std::shared_ptr<PlatformHAL> platform_hal);
    static std::shared_ptr<PlatformHAL> get();
};

class CortexM7HAL : public PlatformHAL {
public:
    CortexM7HAL();
    ~CortexM7HAL() override;
    
    HALResult initialize() override;
    HALResult shutdown() override;
    HALResult reset() override;
    
    HALState get_state() const override;
    HardwarePlatform get_platform() const override { return HardwarePlatform::CORTEX_M7; }
    BoardType get_board_type() const override;
    HardwareVersion get_hardware_version() const override;
    HardwareCapabilities get_capabilities() const override;
    
    HALResult perform_self_test() override;
    HALResult get_last_error() const override;
    std::string get_error_description() const override;
    
    std::shared_ptr<HardwareTimer> get_timer(TimerChannel channel) override;
    std::shared_ptr<SystemClock> get_system_clock() override;
    std::shared_ptr<HighResolutionTimer> get_high_resolution_timer() override;
    
    std::shared_ptr<InterruptController> get_interrupt_controller() override;
    std::shared_ptr<DMAController> get_dma_controller() override;
    
    std::shared_ptr<MemoryProtectionUnit> get_mpu() override;
    std::shared_ptr<StackProtection> get_stack_protection() override;
    std::shared_ptr<HeapProtection> get_heap_protection() override;
    
    HALResult configure_clock_tree(uint32_t system_clock_hz) override;
    uint32_t get_system_clock_frequency() const override;
    uint32_t get_peripheral_clock_frequency() const override;
    
    HALResult enable_cache() override;
    HALResult disable_cache() override;
    HALResult flush_cache() override;
    HALResult invalidate_cache() override;
    
    HALResult configure_power_mode(PowerMode mode) override;
    PowerMode get_current_power_mode() const override;
    
    HALResult trigger_system_reset() override;
    ResetReason get_reset_reason() const override;
    
    uint32_t get_unique_device_id() const override;
    uint32_t get_flash_size() const override;
    uint32_t get_ram_size() const override;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

class PowerPCHAL : public PlatformHAL {
public:
    PowerPCHAL();
    ~PowerPCHAL() override;
    
    HALResult initialize() override;
    HALResult shutdown() override;
    HALResult reset() override;
    
    HALState get_state() const override;
    HardwarePlatform get_platform() const override { return HardwarePlatform::POWERPC; }
    BoardType get_board_type() const override;
    HardwareVersion get_hardware_version() const override;
    HardwareCapabilities get_capabilities() const override;
    
    HALResult perform_self_test() override;
    HALResult get_last_error() const override;
    std::string get_error_description() const override;
    
    std::shared_ptr<HardwareTimer> get_timer(TimerChannel channel) override;
    std::shared_ptr<SystemClock> get_system_clock() override;
    std::shared_ptr<HighResolutionTimer> get_high_resolution_timer() override;
    
    std::shared_ptr<InterruptController> get_interrupt_controller() override;
    std::shared_ptr<DMAController> get_dma_controller() override;
    
    std::shared_ptr<MemoryProtectionUnit> get_mpu() override;
    std::shared_ptr<StackProtection> get_stack_protection() override;
    std::shared_ptr<HeapProtection> get_heap_protection() override;
    
    HALResult configure_clock_tree(uint32_t system_clock_hz) override;
    uint32_t get_system_clock_frequency() const override;
    uint32_t get_peripheral_clock_frequency() const override;
    
    HALResult enable_cache() override;
    HALResult disable_cache() override;
    HALResult flush_cache() override;
    HALResult invalidate_cache() override;
    
    HALResult configure_power_mode(PowerMode mode) override;
    PowerMode get_current_power_mode() const override;
    
    HALResult trigger_system_reset() override;
    ResetReason get_reset_reason() const override;
    
    uint32_t get_unique_device_id() const override;
    uint32_t get_flash_size() const override;
    uint32_t get_ram_size() const override;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

class SimulationHAL : public PlatformHAL {
public:
    SimulationHAL();
    ~SimulationHAL() override;
    
    HALResult initialize() override;
    HALResult shutdown() override;
    HALResult reset() override;
    
    HALState get_state() const override;
    HardwarePlatform get_platform() const override { return HardwarePlatform::SIMULATION; }
    BoardType get_board_type() const override { return BoardType::SIMULATION_BOARD; }
    HardwareVersion get_hardware_version() const override;
    HardwareCapabilities get_capabilities() const override;
    
    HALResult perform_self_test() override;
    HALResult get_last_error() const override;
    std::string get_error_description() const override;
    
    std::shared_ptr<HardwareTimer> get_timer(TimerChannel channel) override;
    std::shared_ptr<SystemClock> get_system_clock() override;
    std::shared_ptr<HighResolutionTimer> get_high_resolution_timer() override;
    
    std::shared_ptr<InterruptController> get_interrupt_controller() override;
    std::shared_ptr<DMAController> get_dma_controller() override;
    
    std::shared_ptr<MemoryProtectionUnit> get_mpu() override;
    std::shared_ptr<StackProtection> get_stack_protection() override;
    std::shared_ptr<HeapProtection> get_heap_protection() override;
    bool get_fcc_memory_protection_layout(
        FCCMemoryProtectionLayout& layout) const override;
    
    HALResult configure_clock_tree(uint32_t system_clock_hz) override;
    uint32_t get_system_clock_frequency() const override;
    uint32_t get_peripheral_clock_frequency() const override;
    
    HALResult enable_cache() override;
    HALResult disable_cache() override;
    HALResult flush_cache() override;
    HALResult invalidate_cache() override;
    
    HALResult configure_power_mode(PowerMode mode) override;
    PowerMode get_current_power_mode() const override;
    
    HALResult trigger_system_reset() override;
    ResetReason get_reset_reason() const override;
    
    uint32_t get_unique_device_id() const override;
    uint32_t get_flash_size() const override;
    uint32_t get_ram_size() const override;
    
    void inject_fault(const std::string& component, const std::string& fault_type);
    void clear_fault(const std::string& component);
    void set_simulation_speed(float speed_multiplier);
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

} // namespace platform
} // namespace hal
} // namespace autopilot
