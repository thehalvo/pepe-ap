#ifndef WATCHDOG_MONITOR_H
#define WATCHDOG_MONITOR_H

#include "ap_types.h"
#include <cstdint>
#include <chrono>
#include <memory>
#include <functional>
#include <atomic>

namespace ap {

/**
 * @brief Watchdog monitoring result codes
 */
enum class WatchdogResult {
    SUCCESS,
    ERROR_NOT_INITIALIZED,
    ERROR_INVALID_PARAMETER,
    ERROR_ALREADY_ENABLED,
    ERROR_NOT_ENABLED,
    ERROR_HARDWARE_FAULT
};

/**
 * @brief Watchdog status information for certification reporting
 */
struct WatchdogStatus {
    bool enabled{false};
    uint32_t timeout_ms{0};
    uint64_t kick_count{0};
    uint64_t missed_deadline_count{0};
    std::chrono::steady_clock::time_point last_kick_time;
    std::chrono::steady_clock::time_point last_deadline_miss_time;
};

/**
 * @brief Abstract watchdog monitor interface
 *
 * This interface provides a hardware-agnostic watchdog monitoring capability
 * for the FCC control loop. Implementations may wrap hardware watchdog timers
 * (via BSP) or provide software-based watchdog functionality.
 *
 * Requirement: [SR-FCC-08] The system shall implement watchdog monitoring
 * to detect software lockup conditions within 50 ms.
 *
 * DAL: A (catastrophic failure condition - loss of flight control)
 */
class WatchdogMonitor {
public:
    virtual ~WatchdogMonitor() = default;

    /**
     * @brief Enable watchdog monitoring with specified timeout
     * @param timeout_ms Watchdog timeout in milliseconds (must be <= 50ms per SR-FCC-08)
     * @return WatchdogResult indicating success or failure
     */
    virtual WatchdogResult enable(uint32_t timeout_ms) = 0;

    /**
     * @brief Kick (reset) the watchdog timer
     *
     * Must be called periodically from the FCC control loop to prevent
     * watchdog timeout. For a 50Hz control loop, this should be called
     * every 20ms cycle.
     *
     * @return WatchdogResult indicating success or failure
     */
    virtual WatchdogResult kick() = 0;

    /**
     * @brief Disable watchdog monitoring
     * @return WatchdogResult indicating success or failure
     */
    virtual WatchdogResult disable() = 0;

    /**
     * @brief Check if watchdog is currently enabled
     * @return true if watchdog monitoring is active
     */
    virtual bool isEnabled() const = 0;

    /**
     * @brief Get current watchdog status for monitoring/certification
     * @return WatchdogStatus containing current watchdog state
     */
    virtual WatchdogStatus getStatus() const = 0;

    /**
     * @brief Get configured timeout value
     * @return Timeout in milliseconds, 0 if not configured
     */
    virtual uint32_t getTimeoutMs() const = 0;

    /**
     * @brief Check if a deadline was missed since last kick
     *
     * This provides a soft check before the hardware watchdog triggers,
     * allowing for graceful degradation or logging.
     *
     * @return true if the kick interval exceeded the expected deadline
     */
    virtual bool wasDeadlineMissed() const = 0;
};

/**
 * @brief Software-based watchdog monitor implementation
 *
 * This implementation provides watchdog monitoring using software timing.
 * It tracks kick intervals and can optionally invoke a timeout callback
 * for logging or graceful degradation before hardware watchdog triggers.
 *
 * Note: For production use with hardware watchdog, use BSPWatchdogAdapter instead.
 */
class SoftwareWatchdogMonitor : public WatchdogMonitor {
public:
    using TimeoutCallback = std::function<void()>;

    SoftwareWatchdogMonitor() = default;
    ~SoftwareWatchdogMonitor() override = default;

    WatchdogResult enable(uint32_t timeout_ms) override {
        if (timeout_ms < 10 || timeout_ms > 1000) {
            return WatchdogResult::ERROR_INVALID_PARAMETER;
        }
        if (enabled_) {
            return WatchdogResult::ERROR_ALREADY_ENABLED;
        }

        timeout_ms_ = timeout_ms;
        kick_count_ = 0;
        missed_deadline_count_ = 0;
        last_kick_time_ = std::chrono::steady_clock::now();
        deadline_missed_ = false;
        enabled_ = true;

        return WatchdogResult::SUCCESS;
    }

    WatchdogResult kick() override {
        if (!enabled_) {
            return WatchdogResult::ERROR_NOT_ENABLED;
        }

        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_kick_time_).count();

        // Check if we exceeded the expected deadline (for monitoring)
        if (elapsed > static_cast<int64_t>(timeout_ms_)) {
            deadline_missed_ = true;
            missed_deadline_count_++;
            last_deadline_miss_time_ = now;

            if (timeout_callback_) {
                timeout_callback_();
            }
        } else {
            deadline_missed_ = false;
        }

        last_kick_time_ = now;
        kick_count_++;

        return WatchdogResult::SUCCESS;
    }

    WatchdogResult disable() override {
        if (!enabled_) {
            return WatchdogResult::ERROR_NOT_ENABLED;
        }

        enabled_ = false;
        return WatchdogResult::SUCCESS;
    }

    bool isEnabled() const override {
        return enabled_;
    }

    WatchdogStatus getStatus() const override {
        WatchdogStatus status;
        status.enabled = enabled_;
        status.timeout_ms = timeout_ms_;
        status.kick_count = kick_count_;
        status.missed_deadline_count = missed_deadline_count_;
        status.last_kick_time = last_kick_time_;
        status.last_deadline_miss_time = last_deadline_miss_time_;
        return status;
    }

    uint32_t getTimeoutMs() const override {
        return timeout_ms_;
    }

    bool wasDeadlineMissed() const override {
        return deadline_missed_;
    }

    /**
     * @brief Set callback to invoke when deadline is missed
     * @param callback Function to call on deadline miss
     */
    void setTimeoutCallback(TimeoutCallback callback) {
        timeout_callback_ = std::move(callback);
    }

private:
    std::atomic<bool> enabled_{false};
    uint32_t timeout_ms_{0};
    std::atomic<uint64_t> kick_count_{0};
    std::atomic<uint64_t> missed_deadline_count_{0};
    std::chrono::steady_clock::time_point last_kick_time_;
    std::chrono::steady_clock::time_point last_deadline_miss_time_;
    std::atomic<bool> deadline_missed_{false};
    TimeoutCallback timeout_callback_;
};

} // namespace ap temporarily closed for forward declaration

namespace autopilot {
namespace hal {
    class BoardSupportPackage;
} // namespace hal
} // namespace autopilot

namespace ap {

namespace hal {
    using BoardSupportPackage = autopilot::hal::BoardSupportPackage;
}

/**
 * @brief Adapter to wrap BSP hardware watchdog as WatchdogMonitor
 *
 * This adapter connects the WatchdogMonitor interface to the hardware
 * watchdog provided by the Board Support Package (BSP).
 */
class BSPWatchdogAdapter : public WatchdogMonitor {
public:
    explicit BSPWatchdogAdapter(std::shared_ptr<hal::BoardSupportPackage> bsp)
        : bsp_(std::move(bsp)) {}

    ~BSPWatchdogAdapter() override {
        if (enabled_) {
            disable();
        }
    }

    WatchdogResult enable(uint32_t timeout_ms) override;
    WatchdogResult kick() override;
    WatchdogResult disable() override;
    bool isEnabled() const override { return enabled_; }
    WatchdogStatus getStatus() const override;
    uint32_t getTimeoutMs() const override { return timeout_ms_; }
    bool wasDeadlineMissed() const override;

private:
    std::shared_ptr<hal::BoardSupportPackage> bsp_;
    std::atomic<bool> enabled_{false};
    uint32_t timeout_ms_{0};
    std::atomic<uint64_t> kick_count_{0};
    std::atomic<uint64_t> missed_deadline_count_{0};
    std::chrono::steady_clock::time_point last_kick_time_;
    std::chrono::steady_clock::time_point last_deadline_miss_time_;
    std::atomic<bool> deadline_missed_{false};
};

/**
 * @brief Factory for creating watchdog monitors
 */
class WatchdogMonitorFactory {
public:
    /**
     * @brief Create a software-based watchdog monitor
     * @return Unique pointer to software watchdog monitor
     */
    static std::unique_ptr<WatchdogMonitor> createSoftwareWatchdog() {
        return std::make_unique<SoftwareWatchdogMonitor>();
    }

    /**
     * @brief Create a BSP-backed hardware watchdog monitor
     * @param bsp Board Support Package providing hardware watchdog
     * @return Unique pointer to BSP watchdog adapter
     */
    static std::unique_ptr<WatchdogMonitor> createHardwareWatchdog(
        std::shared_ptr<hal::BoardSupportPackage> bsp) {
        return std::make_unique<BSPWatchdogAdapter>(std::move(bsp));
    }
};

/**
 * @brief Watchdog timeout value per SR-FCC-08 requirement
 *
 * The system shall implement watchdog monitoring to detect software
 * lockup conditions within 50 ms. For a 50Hz control loop (20ms cycle),
 * a 50ms timeout allows for missing 2-3 cycles before triggering.
 */
constexpr uint32_t FCC_WATCHDOG_TIMEOUT_MS = 50;

} // namespace ap

#endif // WATCHDOG_MONITOR_H
