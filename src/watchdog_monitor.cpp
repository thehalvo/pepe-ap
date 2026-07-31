#include "watchdog_monitor.h"
#include "hal/board_support_package.h"
#include "logger.h"

namespace ap {

using autopilot::hal::HALResult;

// BSPWatchdogAdapter Implementation

WatchdogResult BSPWatchdogAdapter::enable(uint32_t timeout_ms) {
    if (!bsp_) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "BSPWatchdogAdapter: BSP not initialized");
        return WatchdogResult::ERROR_NOT_INITIALIZED;
    }

    if (timeout_ms < 10 || timeout_ms > 1000) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "BSPWatchdogAdapter: Invalid timeout " +
                    std::to_string(timeout_ms) + "ms (must be 10-1000ms)");
        return WatchdogResult::ERROR_INVALID_PARAMETER;
    }

    if (enabled_) {
        return WatchdogResult::ERROR_ALREADY_ENABLED;
    }

    HALResult hal_result = bsp_->enable_hardware_watchdog(timeout_ms);
    if (hal_result != HALResult::SUCCESS) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "BSPWatchdogAdapter: Hardware watchdog enable failed (HAL result: " +
                    std::to_string(static_cast<int>(hal_result)) + ")");
        return WatchdogResult::ERROR_HARDWARE_FAULT;
    }

    timeout_ms_ = timeout_ms;
    kick_count_ = 0;
    missed_deadline_count_ = 0;
    last_kick_time_ = std::chrono::steady_clock::now();
    deadline_missed_ = false;
    enabled_ = true;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "BSPWatchdogAdapter: Hardware watchdog enabled with " +
               std::to_string(timeout_ms) + "ms timeout");

    return WatchdogResult::SUCCESS;
}

WatchdogResult BSPWatchdogAdapter::kick() {
    if (!bsp_) {
        return WatchdogResult::ERROR_NOT_INITIALIZED;
    }

    if (!enabled_) {
        return WatchdogResult::ERROR_NOT_ENABLED;
    }

    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_kick_time_).count();

    // Check if we exceeded the expected deadline (for monitoring/soft warning)
    if (elapsed > static_cast<int64_t>(timeout_ms_)) {
        deadline_missed_ = true;
        missed_deadline_count_++;
        last_deadline_miss_time_ = now;

        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "BSPWatchdogAdapter: Deadline missed - elapsed " +
                      std::to_string(elapsed) + "ms > timeout " +
                      std::to_string(timeout_ms_) + "ms");
    } else {
        deadline_missed_ = false;
    }

    // Kick the hardware watchdog via BSP
    HALResult hal_result = bsp_->kick_hardware_watchdog();
    if (hal_result != HALResult::SUCCESS) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "BSPWatchdogAdapter: Hardware watchdog kick failed (HAL result: " +
                    std::to_string(static_cast<int>(hal_result)) + ")");
        return WatchdogResult::ERROR_HARDWARE_FAULT;
    }

    last_kick_time_ = now;
    kick_count_++;

    return WatchdogResult::SUCCESS;
}

WatchdogResult BSPWatchdogAdapter::disable() {
    if (!bsp_) {
        return WatchdogResult::ERROR_NOT_INITIALIZED;
    }

    if (!enabled_) {
        return WatchdogResult::ERROR_NOT_ENABLED;
    }

    HALResult hal_result = bsp_->disable_hardware_watchdog();
    if (hal_result != HALResult::SUCCESS) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "BSPWatchdogAdapter: Hardware watchdog disable failed (HAL result: " +
                    std::to_string(static_cast<int>(hal_result)) + ")");
        return WatchdogResult::ERROR_HARDWARE_FAULT;
    }

    enabled_ = false;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "BSPWatchdogAdapter: Hardware watchdog disabled after " +
               std::to_string(kick_count_.load()) + " kicks, " +
               std::to_string(missed_deadline_count_.load()) + " deadline misses");

    return WatchdogResult::SUCCESS;
}

WatchdogStatus BSPWatchdogAdapter::getStatus() const {
    WatchdogStatus status;
    status.enabled = enabled_;
    status.timeout_ms = timeout_ms_;
    status.kick_count = kick_count_;
    status.missed_deadline_count = missed_deadline_count_;
    status.last_kick_time = last_kick_time_;
    status.last_deadline_miss_time = last_deadline_miss_time_;
    return status;
}

bool BSPWatchdogAdapter::wasDeadlineMissed() const {
    return deadline_missed_;
}

} // namespace ap
