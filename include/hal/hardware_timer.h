#pragma once

#include "hal_types.h"
#include <chrono>
#include <functional>

namespace autopilot {
namespace hal {

class HardwareTimer {
public:
    enum class TimerMode {
        ONE_SHOT,
        PERIODIC,
        PWM,
        INPUT_CAPTURE,
        OUTPUT_COMPARE
    };
    
    enum class ClockSource {
        INTERNAL,
        EXTERNAL,
        PLL,
        CRYSTAL
    };
    
    struct TimerConfig {
        TimerChannel channel;
        TimerMode mode;
        ClockSource clock_source;
        uint32_t prescaler;
        uint32_t period;
        InterruptPriority interrupt_priority;
        bool enable_interrupt;
    };
    
    struct CaptureConfig {
        enum Edge {
            RISING,
            FALLING,
            BOTH
        };
        Edge trigger_edge;
        bool enable_filter;
        uint8_t filter_samples;
    };
    
    struct PWMConfig {
        uint32_t frequency_hz;
        float duty_cycle_percent;
        bool inverted;
    };
    
    virtual ~HardwareTimer() = default;
    
    virtual HALResult configure(const TimerConfig& config) = 0;
    virtual HALResult start() = 0;
    virtual HALResult stop() = 0;
    virtual HALResult reset() = 0;
    
    virtual HALResult set_period(std::chrono::microseconds period) = 0;
    virtual std::chrono::microseconds get_period() const = 0;
    
    virtual HALResult set_callback(TimerCallback callback) = 0;
    virtual HALResult clear_callback() = 0;
    
    virtual uint32_t get_counter_value() const = 0;
    virtual HALResult set_counter_value(uint32_t value) = 0;
    
    virtual HALResult configure_pwm(const PWMConfig& config) = 0;
    virtual HALResult set_duty_cycle(float duty_cycle_percent) = 0;
    virtual float get_duty_cycle() const = 0;
    
    virtual HALResult configure_input_capture(const CaptureConfig& config) = 0;
    virtual HALResult get_capture_value(uint32_t& value) const = 0;
    virtual bool is_capture_available() const = 0;
    
    virtual HALResult enable_interrupt() = 0;
    virtual HALResult disable_interrupt() = 0;
    virtual bool is_interrupt_pending() const = 0;
    virtual HALResult clear_interrupt_flag() = 0;
    
    virtual TimerMode get_mode() const = 0;
    virtual bool is_running() const = 0;
};

class SystemClock {
public:
    virtual ~SystemClock() = default;
    
    virtual std::chrono::microseconds get_system_time() const = 0;
    virtual std::chrono::microseconds get_monotonic_time() const = 0;
    virtual HALResult set_system_time(std::chrono::microseconds time) = 0;
    
    virtual uint32_t get_tick_count() const = 0;
    virtual uint32_t get_tick_frequency() const = 0;
    
    virtual HALResult delay_microseconds(uint32_t microseconds) = 0;
    virtual HALResult delay_milliseconds(uint32_t milliseconds) = 0;
    
    virtual std::chrono::nanoseconds get_clock_resolution() const = 0;
    virtual float get_clock_accuracy_ppm() const = 0;
};

class HighResolutionTimer {
public:
    virtual ~HighResolutionTimer() = default;
    
    virtual HALResult start() = 0;
    virtual HALResult stop() = 0;
    virtual std::chrono::nanoseconds elapsed() const = 0;
    virtual HALResult reset() = 0;
    
    virtual std::chrono::nanoseconds get_resolution() const = 0;
    virtual bool is_running() const = 0;
};

} // namespace hal
} // namespace autopilot