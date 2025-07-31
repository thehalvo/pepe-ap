#pragma once

#include "hal_types.h"
#include <functional>
#include <vector>

namespace autopilot {
namespace hal {

class InterruptController {
public:
    enum class InterruptSource {
        TIMER_0,
        TIMER_1,
        TIMER_2,
        TIMER_3,
        UART_0_RX,
        UART_0_TX,
        UART_1_RX,
        UART_1_TX,
        SPI_0,
        SPI_1,
        I2C_0,
        I2C_1,
        DMA_0_COMPLETE,
        DMA_1_COMPLETE,
        DMA_2_COMPLETE,
        DMA_3_COMPLETE,
        GPIO_0,
        GPIO_1,
        ADC_CONVERSION_COMPLETE,
        WATCHDOG,
        POWER_FAULT,
        EXTERNAL_0,
        EXTERNAL_1,
        EXTERNAL_2,
        EXTERNAL_3,
        SOFTWARE_0,
        SOFTWARE_1
    };
    
    enum class TriggerMode {
        LEVEL_HIGH,
        LEVEL_LOW,
        EDGE_RISING,
        EDGE_FALLING,
        EDGE_BOTH
    };
    
    struct InterruptConfig {
        InterruptSource source;
        InterruptPriority priority;
        TriggerMode trigger_mode;
        bool enable_nesting;
        bool wake_from_sleep;
    };
    
    struct InterruptStatistics {
        uint64_t total_count;
        uint64_t missed_count;
        std::chrono::microseconds max_latency;
        std::chrono::microseconds min_latency;
        std::chrono::microseconds avg_latency;
        std::chrono::microseconds last_timestamp;
    };
    
    virtual ~InterruptController() = default;
    
    virtual HALResult initialize() = 0;
    virtual HALResult shutdown() = 0;
    
    virtual HALResult register_handler(InterruptSource source, 
                                     InterruptHandler handler,
                                     const InterruptConfig& config) = 0;
    virtual HALResult unregister_handler(InterruptSource source) = 0;
    
    virtual HALResult enable_interrupt(InterruptSource source) = 0;
    virtual HALResult disable_interrupt(InterruptSource source) = 0;
    virtual bool is_interrupt_enabled(InterruptSource source) const = 0;
    
    virtual HALResult set_priority(InterruptSource source, InterruptPriority priority) = 0;
    virtual InterruptPriority get_priority(InterruptSource source) const = 0;
    
    virtual HALResult mask_interrupt(InterruptSource source) = 0;
    virtual HALResult unmask_interrupt(InterruptSource source) = 0;
    virtual bool is_interrupt_masked(InterruptSource source) const = 0;
    
    virtual bool is_interrupt_pending(InterruptSource source) const = 0;
    virtual HALResult clear_pending(InterruptSource source) = 0;
    
    virtual HALResult trigger_software_interrupt(InterruptSource source) = 0;
    
    virtual HALResult enable_global_interrupts() = 0;
    virtual HALResult disable_global_interrupts() = 0;
    virtual bool are_interrupts_enabled() const = 0;
    
    virtual InterruptStatistics get_statistics(InterruptSource source) const = 0;
    virtual HALResult reset_statistics(InterruptSource source) = 0;
    
    virtual std::vector<InterruptSource> get_active_interrupts() const = 0;
    virtual uint32_t get_current_interrupt_level() const = 0;
    
    class ScopedInterruptLock {
    public:
        explicit ScopedInterruptLock(InterruptController& controller) 
            : controller_(controller), was_enabled_(controller.are_interrupts_enabled()) {
            if (was_enabled_) {
                controller_.disable_global_interrupts();
            }
        }
        
        ~ScopedInterruptLock() {
            if (was_enabled_) {
                controller_.enable_global_interrupts();
            }
        }
        
        ScopedInterruptLock(const ScopedInterruptLock&) = delete;
        ScopedInterruptLock& operator=(const ScopedInterruptLock&) = delete;
        
    private:
        InterruptController& controller_;
        bool was_enabled_;
    };
};

} // namespace hal
} // namespace autopilot