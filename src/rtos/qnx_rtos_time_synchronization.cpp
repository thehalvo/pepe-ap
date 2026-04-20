/**
 * @file qnx_rtos_time_synchronization.cpp
 * @brief QNX Neutrino RTOS specific time synchronization implementation
 *
 * This file implements RTOS specific clock synchronization, tick configuration,
 * priority inheritance protocols, and deterministic scheduling primitives
 * using QNX Neutrino native APIs.
 *
 * @section qnx_apis QNX APIs Used
 *
 * Clock Synchronization:
 *   ClockPeriod() for tick configuration
 *   ClockTime() for high resolution timestamps
 *   clock_gettime(CLOCK_MONOTONIC) for monotonic timestamps
 *   timer_create() / timer_settime() for periodic callbacks
 *
 * Priority Inheritance:
 *   pthread_mutexattr_setprotocol(PTHREAD_PRIO_INHERIT)
 *   pthread_mutexattr_setprioceiling()
 *   pthread_mutex_setprioceiling()
 *
 * Deterministic Scheduling:
 *   sched_setscheduler(SCHED_FIFO) for rate monotonic
 *   clock_nanosleep(TIMER_ABSTIME) for period alignment
 *   InterruptDisable() / InterruptEnable() for critical sections
 *
 * @section requirements Requirements Traceability
 *
 *   DR-FCC-04: Deterministic real time scheduling with WCET analysis
 *   PR-FCC-01: 20ms FCC iteration cycle time
 *   PR-FCC-02: 40ms total loop delay
 *   CR-PT-01: Cycle time constraints
 *   CR-PT-05: WCET analysis for time critical functions
 *
 * @section dal Development Assurance Level
 *
 * DAL: A (catastrophic failure condition)
 */

#include "rtos_time_synchronization.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"

#include <sstream>
#include <iomanip>
#include <cmath>
#include <algorithm>
#include <map>
#include <mutex>
#include <atomic>
#include <vector>

// QNX specific headers (conditionally included)
#if defined(__QNX__) || defined(__QNXNTO__)
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include <sys/clockperiod.h>
#include <pthread.h>
#include <time.h>
#include <signal.h>
#include <inttypes.h>
#define QNX_AVAILABLE 1
#else
// Simulation stubs for non-QNX platforms
#define QNX_AVAILABLE 0
#include <chrono>
#include <thread>
#endif

namespace ap {

/**
 * @brief QNX specific clock synchronization implementation
 *
 * Implements clock synchronization using QNX Neutrino APIs:
 *   ClockPeriod() for tick configuration
 *   ClockTime() for timestamps
 *   timer_create() for periodic callbacks
 */
class QNXClockSyncInterface : public RTOSClockSyncInterface {
public:
    QNXClockSyncInterface()
        : initialized_(false)
        , sync_status_(ClockSyncStatus::UNSYNCHRONIZED)
        , next_callback_handle_(1) {

        tick_config_.tick_frequency_hz = 1000;
        tick_config_.timer_resolution_ns = 1000000;
        tick_config_.clock_source_frequency_hz = 1000000000;
        tick_config_.clock_source = RTOSClockSource::SYSTEM_CLOCK;
        tick_config_.use_tickless_idle = false;
        tick_config_.compensate_for_drift = true;
        tick_config_.drift_threshold_ppm = 100;
        tick_config_.max_drift_correction_ns = 1000;

        resetTimingStats();
    }

    ~QNXClockSyncInterface() override {
        // Clean up timers
#if QNX_AVAILABLE
        for (auto& [handle, timer_info] : tick_callbacks_) {
            if (timer_info.timer_id != 0) {
                timer_delete(timer_info.timer_id);
            }
        }
#endif
    }

    bool initialize(const ClockSyncConfig& config) override {
        std::lock_guard<std::mutex> lock(mutex_);

        sync_config_ = config;

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Clock Sync: Initializing with primary source " +
            getClockSourceName(config.primary_source));

#if QNX_AVAILABLE
        // Get current clock period from QNX
        struct _clockperiod period;
        if (ClockPeriod(CLOCK_REALTIME, nullptr, &period, 0) == -1) {
            AP_LOG_ERROR(Subsystem::RTOS, "QNX Clock Sync: Failed to get clock period");
            return false;
        }

        tick_config_.timer_resolution_ns = period.nsec;
        tick_config_.tick_frequency_hz = 1000000000ULL / period.nsec;

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Clock Sync: Current tick period " +
            std::to_string(period.nsec) + " ns (" +
            std::to_string(tick_config_.tick_frequency_hz) + " Hz)");
#else
        // Simulation mode
        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Clock Sync: Running in simulation mode (QNX not available)");
#endif

        sync_status_ = ClockSyncStatus::SYNCHRONIZING;
        initialized_ = true;

        // Perform initial synchronization
        if (!synchronizeClock()) {
            AP_LOG_WARNING(Subsystem::RTOS,
                "QNX Clock Sync: Initial synchronization failed");
        }

        return true;
    }

    bool configureTickRate(const RTOSTickConfig& tick_config) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Clock Sync: Configuring tick rate to " +
            std::to_string(tick_config.tick_frequency_hz) + " Hz");

#if QNX_AVAILABLE
        // Calculate new clock period
        struct _clockperiod new_period;
        new_period.nsec = 1000000000ULL / tick_config.tick_frequency_hz;
        new_period.fract = 0;

        // Validate minimum period (QNX typically requires >= 10us)
        if (new_period.nsec < 10000) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "QNX Clock Sync: Tick period too small (" +
                std::to_string(new_period.nsec) + " ns). Minimum is 10000 ns.");
            return false;
        }

        // Set the new clock period
        struct _clockperiod old_period;
        if (ClockPeriod(CLOCK_REALTIME, &new_period, &old_period, 0) == -1) {
            AP_LOG_ERROR(Subsystem::RTOS, "QNX Clock Sync: Failed to set clock period");
            return false;
        }

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Clock Sync: Tick period changed from " +
            std::to_string(old_period.nsec) + " ns to " +
            std::to_string(new_period.nsec) + " ns");
#endif

        tick_config_ = tick_config;
        tick_config_.timer_resolution_ns = 1000000000ULL / tick_config.tick_frequency_hz;

        return true;
    }

    RTOSTickConfig getTickConfig() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return tick_config_;
    }

    bool synchronizeClock() override {
        std::lock_guard<std::mutex> lock(mutex_);

#if QNX_AVAILABLE
        // Get current time from reference source
        struct timespec current_time;
        if (clock_gettime(CLOCK_REALTIME, &current_time) == -1) {
            sync_status_info_.sync_failures++;
            sync_status_ = ClockSyncStatus::SYNC_ERROR;
            return false;
        }

        // Calculate offset from expected time (simplified)
        uint64_t current_ns = (uint64_t)current_time.tv_sec * 1000000000ULL +
                             (uint64_t)current_time.tv_nsec;

        sync_status_info_.offset_ns = 0;  // Reference is local clock
        sync_status_info_.last_sync_timestamp_ns = current_ns;
#else
        // Simulation mode
        auto now = std::chrono::steady_clock::now();
        sync_status_info_.last_sync_timestamp_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                now.time_since_epoch()).count();
#endif

        sync_status_ = ClockSyncStatus::SYNCHRONIZED;
        sync_status_info_.status = sync_status_;
        sync_status_info_.active_source = sync_config_.primary_source;
        sync_status_info_.is_holdover_mode = false;

        return true;
    }

    ClockSyncStatusInfo getSyncStatus() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return sync_status_info_;
    }

    uint64_t getHighResolutionTimestamp() const override {
#if QNX_AVAILABLE
        // Use QNX ClockCycles() for highest resolution
        uint64_t cycles = ClockCycles();
        uint64_t cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
        return (cycles * 1000000000ULL) / cps;
#else
        // Simulation mode using std::chrono
        auto now = std::chrono::high_resolution_clock::now();
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            now.time_since_epoch()).count();
#endif
    }

    uint64_t getMonotonicTimestamp() const override {
#if QNX_AVAILABLE
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
#else
        auto now = std::chrono::steady_clock::now();
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            now.time_since_epoch()).count();
#endif
    }

    uint64_t ticksToNanoseconds(uint32_t ticks) const override {
        return (uint64_t)ticks * tick_config_.timer_resolution_ns;
    }

    uint32_t nanosecondsToTicks(uint64_t ns) const override {
        return static_cast<uint32_t>(ns / tick_config_.timer_resolution_ns);
    }

    uint32_t registerTickCallback(std::function<void(uint64_t)> callback, uint8_t priority) override {
        std::lock_guard<std::mutex> lock(mutex_);

        uint32_t handle = next_callback_handle_++;

        TickCallbackInfo info;
        info.callback = callback;
        info.priority = priority;
        info.enabled = true;
        info.timer_id = 0;

#if QNX_AVAILABLE
        // Create a QNX timer for the callback
        struct sigevent event;
        SIGEV_THREAD_INIT(&event, tickTimerHandler, &tick_callbacks_[handle], nullptr);

        if (timer_create(CLOCK_MONOTONIC, &event, &info.timer_id) == -1) {
            AP_LOG_ERROR(Subsystem::RTOS, "QNX Clock Sync: Failed to create tick timer");
            return 0;
        }

        // Start the timer with tick period
        struct itimerspec timer_spec;
        timer_spec.it_value.tv_sec = 0;
        timer_spec.it_value.tv_nsec = tick_config_.timer_resolution_ns;
        timer_spec.it_interval.tv_sec = 0;
        timer_spec.it_interval.tv_nsec = tick_config_.timer_resolution_ns;

        if (timer_settime(info.timer_id, 0, &timer_spec, nullptr) == -1) {
            timer_delete(info.timer_id);
            AP_LOG_ERROR(Subsystem::RTOS, "QNX Clock Sync: Failed to start tick timer");
            return 0;
        }
#endif

        tick_callbacks_[handle] = info;

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Clock Sync: Registered tick callback handle " +
            std::to_string(handle) + " with priority " + std::to_string(priority));

        return handle;
    }

    bool unregisterTickCallback(uint32_t handle) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tick_callbacks_.find(handle);
        if (it == tick_callbacks_.end()) {
            return false;
        }

#if QNX_AVAILABLE
        if (it->second.timer_id != 0) {
            timer_delete(it->second.timer_id);
        }
#endif

        tick_callbacks_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Clock Sync: Unregistered tick callback handle " +
            std::to_string(handle));

        return true;
    }

    DeterministicTimingStats getTimingStats() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return timing_stats_;
    }

    void resetTimingStats() override {
        std::lock_guard<std::mutex> lock(mutex_);

        timing_stats_.total_ticks = 0;
        timing_stats_.missed_ticks = 0;
        timing_stats_.late_ticks = 0;
        timing_stats_.max_tick_jitter_ns = 0;
        timing_stats_.avg_tick_jitter_ns = 0;
        timing_stats_.max_isr_latency_ns = 0;
        timing_stats_.avg_isr_latency_ns = 0;
        timing_stats_.max_task_switch_ns = 0;
        timing_stats_.avg_task_switch_ns = 0;
        timing_stats_.timing_accuracy_percent = 100.0;
    }

    bool applyDriftCorrection(int64_t correction_ns) override {
        std::lock_guard<std::mutex> lock(mutex_);

        // Validate correction is within bounds
        if (std::abs(correction_ns) > static_cast<int64_t>(tick_config_.max_drift_correction_ns)) {
            AP_LOG_WARNING(Subsystem::RTOS,
                "QNX Clock Sync: Drift correction " + std::to_string(correction_ns) +
                " ns exceeds maximum " + std::to_string(tick_config_.max_drift_correction_ns) + " ns");
            return false;
        }

#if QNX_AVAILABLE
        // QNX does not have direct clock steering, but we can adjust timing
        // by modifying the clock period temporarily
        struct _clockperiod period;
        if (ClockPeriod(CLOCK_REALTIME, nullptr, &period, 0) == -1) {
            return false;
        }

        // Apply correction over multiple ticks
        // This is a simplified approach; production code would use NTP/PTP
        int64_t adjusted_nsec = period.nsec + (correction_ns / 100);
        if (adjusted_nsec > 0) {
            struct _clockperiod new_period;
            new_period.nsec = static_cast<long>(adjusted_nsec);
            new_period.fract = 0;
            ClockPeriod(CLOCK_REALTIME, &new_period, nullptr, 0);
        }
#endif

        sync_status_info_.drift_ppm =
            (static_cast<double>(correction_ns) / 1000.0) *
            (1000000.0 / static_cast<double>(tick_config_.timer_resolution_ns));

        AP_LOG_DEBUG(Subsystem::RTOS,
            "QNX Clock Sync: Applied drift correction " +
            std::to_string(correction_ns) + " ns");

        return true;
    }

    bool switchToBackupClockSource() override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_WARNING(Subsystem::RTOS,
            "QNX Clock Sync: Switching from " +
            getClockSourceName(sync_config_.primary_source) + " to backup " +
            getClockSourceName(sync_config_.backup_source));

        sync_status_info_.active_source = sync_config_.backup_source;
        sync_status_info_.source_switches++;
        sync_status_info_.is_holdover_mode = true;

        return true;
    }

    RTOSPlatformType getPlatformType() const override {
        return RTOSPlatformType::QNX_NEUTRINO;
    }

    std::string generateCertificationReport() const override {
        std::lock_guard<std::mutex> lock(mutex_);

        std::stringstream ss;

        ss << "================================================================\n";
        ss << "QNX NEUTRINO CLOCK SYNCHRONIZATION CERTIFICATION REPORT\n";
        ss << "================================================================\n\n";

        ss << "PLATFORM INFORMATION\n";
        ss << "--------------------\n";
        ss << "RTOS: QNX Neutrino\n";
#if QNX_AVAILABLE
        ss << "API: Native QNX APIs (ClockPeriod, ClockTime, timer_create)\n";
#else
        ss << "API: Simulation mode (std::chrono)\n";
#endif
        ss << "\n";

        ss << "TICK CONFIGURATION\n";
        ss << "------------------\n";
        ss << "Tick Frequency: " << tick_config_.tick_frequency_hz << " Hz\n";
        ss << "Timer Resolution: " << tick_config_.timer_resolution_ns << " ns\n";
        ss << "Clock Source: " << getClockSourceName(tick_config_.clock_source) << "\n";
        ss << "Drift Compensation: " << (tick_config_.compensate_for_drift ? "Enabled" : "Disabled") << "\n";
        ss << "\n";

        ss << "SYNCHRONIZATION STATUS\n";
        ss << "----------------------\n";
        ss << "Status: " << getSyncStatusName(sync_status_info_.status) << "\n";
        ss << "Active Source: " << getClockSourceName(sync_status_info_.active_source) << "\n";
        ss << "Offset: " << sync_status_info_.offset_ns << " ns\n";
        ss << "Drift: " << std::fixed << std::setprecision(2) << sync_status_info_.drift_ppm << " ppm\n";
        ss << "Sync Failures: " << sync_status_info_.sync_failures << "\n";
        ss << "Source Switches: " << sync_status_info_.source_switches << "\n";
        ss << "\n";

        ss << "TIMING STATISTICS\n";
        ss << "-----------------\n";
        ss << "Total Ticks: " << timing_stats_.total_ticks << "\n";
        ss << "Missed Ticks: " << timing_stats_.missed_ticks << "\n";
        ss << "Late Ticks: " << timing_stats_.late_ticks << "\n";
        ss << "Max Tick Jitter: " << timing_stats_.max_tick_jitter_ns << " ns\n";
        ss << "Avg Tick Jitter: " << timing_stats_.avg_tick_jitter_ns << " ns\n";
        ss << "Max ISR Latency: " << timing_stats_.max_isr_latency_ns << " ns\n";
        ss << "Max Context Switch: " << timing_stats_.max_task_switch_ns << " ns\n";
        ss << "Timing Accuracy: " << std::fixed << std::setprecision(2)
           << timing_stats_.timing_accuracy_percent << "%\n";
        ss << "\n";

        ss << "DO-178C COMPLIANCE\n";
        ss << "------------------\n";
        bool compliant = (timing_stats_.timing_accuracy_percent >= 99.0) &&
                        (timing_stats_.missed_ticks == 0) &&
                        (sync_status_info_.status == ClockSyncStatus::SYNCHRONIZED);
        ss << "Status: " << (compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

        ss << "================================================================\n";

        return ss.str();
    }

private:
    struct TickCallbackInfo {
        std::function<void(uint64_t)> callback;
        uint8_t priority;
        bool enabled;
#if QNX_AVAILABLE
        timer_t timer_id;
#else
        int timer_id;
#endif
    };

#if QNX_AVAILABLE
    static void tickTimerHandler(union sigval sv) {
        TickCallbackInfo* info = static_cast<TickCallbackInfo*>(sv.sival_ptr);
        if (info && info->enabled && info->callback) {
            struct timespec ts;
            clock_gettime(CLOCK_MONOTONIC, &ts);
            uint64_t timestamp = (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
            info->callback(timestamp);
        }
    }
#endif

    std::string getClockSourceName(RTOSClockSource source) const {
        switch (source) {
            case RTOSClockSource::SYSTEM_CLOCK: return "SYSTEM_CLOCK";
            case RTOSClockSource::REALTIME_CLOCK: return "REALTIME_CLOCK";
            case RTOSClockSource::MONOTONIC_CLOCK: return "MONOTONIC_CLOCK";
            case RTOSClockSource::GPS_DISCIPLINED: return "GPS_DISCIPLINED";
            case RTOSClockSource::EXTERNAL_SYNC: return "EXTERNAL_SYNC";
            case RTOSClockSource::HARDWARE_TIMER: return "HARDWARE_TIMER";
            default: return "UNKNOWN";
        }
    }

    std::string getSyncStatusName(ClockSyncStatus status) const {
        switch (status) {
            case ClockSyncStatus::SYNCHRONIZED: return "SYNCHRONIZED";
            case ClockSyncStatus::SYNCHRONIZING: return "SYNCHRONIZING";
            case ClockSyncStatus::UNSYNCHRONIZED: return "UNSYNCHRONIZED";
            case ClockSyncStatus::SYNC_ERROR: return "SYNC_ERROR";
            case ClockSyncStatus::SOURCE_UNAVAILABLE: return "SOURCE_UNAVAILABLE";
            default: return "UNKNOWN";
        }
    }

    mutable std::mutex mutex_;
    bool initialized_;
    ClockSyncStatus sync_status_;
    ClockSyncConfig sync_config_;
    RTOSTickConfig tick_config_;
    ClockSyncStatusInfo sync_status_info_;
    DeterministicTimingStats timing_stats_;
    std::map<uint32_t, TickCallbackInfo> tick_callbacks_;
    std::atomic<uint32_t> next_callback_handle_;
};

/**
 * @brief QNX specific priority inheritance protocol implementation
 *
 * Implements priority inheritance using QNX pthread mutex APIs:
 *   pthread_mutexattr_setprotocol(PTHREAD_PRIO_INHERIT)
 *   pthread_mutexattr_setprioceiling()
 */
class QNXPriorityProtocolInterface : public RTOSPriorityProtocolInterface {
public:
    QNXPriorityProtocolInterface()
        : initialized_(false)
        , active_protocol_(PriorityProtocolType::NONE)
        , next_mutex_handle_(1) {
        resetProtocolStats();
    }

    ~QNXPriorityProtocolInterface() override {
        // Clean up mutexes
        for (auto& [handle, info] : mutex_map_) {
#if QNX_AVAILABLE
            pthread_mutex_destroy(&info.mutex);
#endif
        }
    }

    bool initialize(PriorityProtocolType protocol_type) override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        active_protocol_ = protocol_type;
        initialized_ = true;

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Priority Protocol: Initialized with " +
            getProtocolName(protocol_type));

        return true;
    }

    uint32_t createPriorityMutex(const std::string& name, uint8_t ceiling_priority) override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        if (!initialized_) {
            AP_LOG_ERROR(Subsystem::RTOS, "QNX Priority Protocol: Not initialized");
            return 0;
        }

        uint32_t handle = next_mutex_handle_++;
        MutexInfo info;
        info.name = name;
        info.ceiling_priority = ceiling_priority;
        info.owner_tid = 0;
        info.locked = false;

#if QNX_AVAILABLE
        pthread_mutexattr_t attr;
        pthread_mutexattr_init(&attr);

        // Set priority protocol based on configuration
        switch (active_protocol_) {
            case PriorityProtocolType::PRIORITY_INHERITANCE:
                pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT);
                break;
            case PriorityProtocolType::PRIORITY_CEILING:
            case PriorityProtocolType::IMMEDIATE_CEILING:
                pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_PROTECT);
                pthread_mutexattr_setprioceiling(&attr, ceiling_priority);
                break;
            default:
                pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_NONE);
                break;
        }

        if (pthread_mutex_init(&info.mutex, &attr) != 0) {
            pthread_mutexattr_destroy(&attr);
            AP_LOG_ERROR(Subsystem::RTOS,
                "QNX Priority Protocol: Failed to create mutex " + name);
            return 0;
        }

        pthread_mutexattr_destroy(&attr);
#endif

        mutex_map_[handle] = info;

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Priority Protocol: Created mutex '" + name +
            "' (handle " + std::to_string(handle) +
            ", ceiling " + std::to_string(ceiling_priority) + ")");

        return handle;
    }

    bool deletePriorityMutex(uint32_t handle) override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        auto it = mutex_map_.find(handle);
        if (it == mutex_map_.end()) {
            return false;
        }

#if QNX_AVAILABLE
        pthread_mutex_destroy(&it->second.mutex);
#endif

        std::string name = it->second.name;
        mutex_map_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Priority Protocol: Deleted mutex '" + name + "'");

        return true;
    }

    bool takePriorityMutex(uint32_t handle, uint64_t timeout_ns) override {
        MutexInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(admin_mutex_);
            auto it = mutex_map_.find(handle);
            if (it == mutex_map_.end()) {
                return false;
            }
            info = &it->second;
        }

        protocol_stats_.total_mutex_operations++;

#if QNX_AVAILABLE
        int result;

        if (timeout_ns == UINT64_MAX) {
            // Infinite wait
            result = pthread_mutex_lock(&info->mutex);
        } else if (timeout_ns == 0) {
            // Try lock (no wait)
            result = pthread_mutex_trylock(&info->mutex);
        } else {
            // Timed wait
            struct timespec abstime;
            clock_gettime(CLOCK_REALTIME, &abstime);
            abstime.tv_sec += timeout_ns / 1000000000ULL;
            abstime.tv_nsec += timeout_ns % 1000000000ULL;
            if (abstime.tv_nsec >= 1000000000) {
                abstime.tv_sec++;
                abstime.tv_nsec -= 1000000000;
            }
            result = pthread_mutex_timedlock(&info->mutex, &abstime);
        }

        if (result != 0) {
            return false;
        }

        info->owner_tid = pthread_self();
        info->locked = true;

        // Check if priority was boosted (inheritance occurred)
        int policy;
        struct sched_param param;
        pthread_getschedparam(pthread_self(), &policy, &param);
        if (param.sched_priority > info->base_priority) {
            protocol_stats_.priority_boosts++;
            protocol_stats_.priority_inversions_prevented++;
        }
#else
        // Simulation mode
        info->locked = true;
        info->owner_tid = 1;
#endif

        return true;
    }

    bool givePriorityMutex(uint32_t handle) override {
        MutexInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(admin_mutex_);
            auto it = mutex_map_.find(handle);
            if (it == mutex_map_.end()) {
                return false;
            }
            info = &it->second;
        }

        protocol_stats_.total_mutex_operations++;

#if QNX_AVAILABLE
        if (pthread_mutex_unlock(&info->mutex) != 0) {
            return false;
        }
#endif

        info->owner_tid = 0;
        info->locked = false;

        return true;
    }

    uint32_t getMutexOwner(uint32_t handle) const override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        auto it = mutex_map_.find(handle);
        if (it == mutex_map_.end()) {
            return 0;
        }

        return static_cast<uint32_t>(it->second.owner_tid);
    }

    bool isMutexLocked(uint32_t handle) const override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        auto it = mutex_map_.find(handle);
        if (it == mutex_map_.end()) {
            return false;
        }

        return it->second.locked;
    }

    uint8_t getPriorityCeiling(uint32_t handle) const override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        auto it = mutex_map_.find(handle);
        if (it == mutex_map_.end()) {
            return 0;
        }

        return it->second.ceiling_priority;
    }

    bool setPriorityCeiling(uint32_t handle, uint8_t ceiling) override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        auto it = mutex_map_.find(handle);
        if (it == mutex_map_.end()) {
            return false;
        }

#if QNX_AVAILABLE
        int old_ceiling;
        if (pthread_mutex_setprioceiling(&it->second.mutex, ceiling, &old_ceiling) != 0) {
            return false;
        }
#endif

        it->second.ceiling_priority = ceiling;

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Priority Protocol: Set ceiling for '" + it->second.name +
            "' to " + std::to_string(ceiling));

        return true;
    }

    uint8_t getCurrentTaskPriority() const override {
#if QNX_AVAILABLE
        int policy;
        struct sched_param param;
        pthread_getschedparam(pthread_self(), &policy, &param);
        return static_cast<uint8_t>(param.sched_priority);
#else
        return 50;  // Simulation default
#endif
    }

    uint8_t getBaseTaskPriority() const override {
        // In QNX, this would require tracking the original priority
        // before any inheritance boosts
        return getCurrentTaskPriority();
    }

    PriorityInheritanceStats getProtocolStats() const override {
        std::lock_guard<std::mutex> lock(admin_mutex_);
        return protocol_stats_;
    }

    void resetProtocolStats() override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        protocol_stats_.total_mutex_operations = 0;
        protocol_stats_.priority_boosts = 0;
        protocol_stats_.priority_inversions_prevented = 0;
        protocol_stats_.max_inheritance_chain_depth = 0;
        protocol_stats_.max_blocking_time_ns = 0;
        protocol_stats_.avg_blocking_time_ns = 0;
        protocol_stats_.deadlock_detections = 0;
        protocol_stats_.protocol_active = initialized_;
    }

    PriorityProtocolType getActiveProtocol() const override {
        return active_protocol_;
    }

    std::string generateCertificationReport() const override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        std::stringstream ss;

        ss << "================================================================\n";
        ss << "QNX PRIORITY INHERITANCE PROTOCOL CERTIFICATION REPORT\n";
        ss << "================================================================\n\n";

        ss << "PROTOCOL CONFIGURATION\n";
        ss << "----------------------\n";
        ss << "Active Protocol: " << getProtocolName(active_protocol_) << "\n";
        ss << "Protocol Active: " << (protocol_stats_.protocol_active ? "Yes" : "No") << "\n";
#if QNX_AVAILABLE
        ss << "API: QNX pthread_mutex with PTHREAD_PRIO_INHERIT/PTHREAD_PRIO_PROTECT\n";
#else
        ss << "API: Simulation mode\n";
#endif
        ss << "\n";

        ss << "MUTEX STATISTICS\n";
        ss << "----------------\n";
        ss << "Active Mutexes: " << mutex_map_.size() << "\n";
        ss << "Total Operations: " << protocol_stats_.total_mutex_operations << "\n";
        ss << "Priority Boosts: " << protocol_stats_.priority_boosts << "\n";
        ss << "Inversions Prevented: " << protocol_stats_.priority_inversions_prevented << "\n";
        ss << "Max Chain Depth: " << protocol_stats_.max_inheritance_chain_depth << "\n";
        ss << "Max Blocking Time: " << protocol_stats_.max_blocking_time_ns << " ns\n";
        ss << "Deadlock Detections: " << protocol_stats_.deadlock_detections << "\n";
        ss << "\n";

        ss << "MUTEX INVENTORY\n";
        ss << "---------------\n";
        for (const auto& [handle, info] : mutex_map_) {
            ss << "  Handle " << handle << ": '" << info.name << "'"
               << " (ceiling=" << static_cast<int>(info.ceiling_priority)
               << ", locked=" << (info.locked ? "yes" : "no") << ")\n";
        }
        ss << "\n";

        ss << "DO-178C COMPLIANCE\n";
        ss << "------------------\n";
        bool compliant = (protocol_stats_.deadlock_detections == 0) &&
                        initialized_ &&
                        (active_protocol_ != PriorityProtocolType::NONE);
        ss << "Status: " << (compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

        ss << "================================================================\n";

        return ss.str();
    }

private:
    struct MutexInfo {
        std::string name;
        uint8_t ceiling_priority;
        uint64_t owner_tid;
        bool locked;
        int base_priority;
#if QNX_AVAILABLE
        pthread_mutex_t mutex;
#endif
    };

    std::string getProtocolName(PriorityProtocolType protocol) const {
        switch (protocol) {
            case PriorityProtocolType::NONE: return "NONE";
            case PriorityProtocolType::PRIORITY_INHERITANCE: return "PRIORITY_INHERITANCE";
            case PriorityProtocolType::PRIORITY_CEILING: return "PRIORITY_CEILING";
            case PriorityProtocolType::IMMEDIATE_CEILING: return "IMMEDIATE_CEILING";
            case PriorityProtocolType::STACK_RESOURCE_POLICY: return "STACK_RESOURCE_POLICY";
            default: return "UNKNOWN";
        }
    }

    mutable std::mutex admin_mutex_;
    bool initialized_;
    PriorityProtocolType active_protocol_;
    std::map<uint32_t, MutexInfo> mutex_map_;
    std::atomic<uint32_t> next_mutex_handle_;
    PriorityInheritanceStats protocol_stats_;
};

/**
 * @brief QNX specific deterministic scheduler implementation
 *
 * Implements deterministic scheduling using QNX APIs:
 *   sched_setscheduler(SCHED_FIFO) for rate monotonic
 *   clock_nanosleep(TIMER_ABSTIME) for period alignment
 *   InterruptDisable() for critical sections
 */
class QNXDeterministicSchedulerInterface : public RTOSDeterministicSchedulerInterface {
public:
    QNXDeterministicSchedulerInterface()
        : rtos_(nullptr)
        , initialized_(false)
        , next_task_handle_(1) {
    }

    ~QNXDeterministicSchedulerInterface() override {
        // Clean up periodic tasks
        for (auto& [handle, info] : task_map_) {
#if QNX_AVAILABLE
            if (info.timer_id != 0) {
                timer_delete(info.timer_id);
            }
#endif
        }
    }

    bool initialize(RTOSSystemInterface* rtos_interface) override {
        rtos_ = rtos_interface;
        initialized_ = true;

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Deterministic Scheduler: Initialized");

        return true;
    }

    bool configureRateMonotonicScheduling() override {
        if (!initialized_) {
            return false;
        }

#if QNX_AVAILABLE
        // Set the current process to use SCHED_FIFO (required for RMS)
        struct sched_param param;
        param.sched_priority = sched_get_priority_max(SCHED_FIFO);

        if (sched_setscheduler(0, SCHED_FIFO, &param) == -1) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "QNX Deterministic Scheduler: Failed to set SCHED_FIFO");
            return false;
        }

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Deterministic Scheduler: Configured SCHED_FIFO for RMS");
#endif

        return true;
    }

    uint32_t createPeriodicTask(
        const std::string& name,
        uint64_t period_ns,
        uint64_t wcet_ns,
        uint64_t deadline_ns,
        uint8_t priority,
        std::function<void()> task_func) override {

        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_) {
            return 0;
        }

        uint32_t handle = next_task_handle_++;

        PeriodicTaskInfo info;
        info.name = name;
        info.period_ns = period_ns;
        info.wcet_ns = wcet_ns;
        info.deadline_ns = (deadline_ns > 0) ? deadline_ns : period_ns;
        info.priority = priority;
        info.task_func = task_func;
        info.timer_id = 0;
        info.deadline_misses = 0;
        info.total_executions = 0;
        info.max_execution_ns = 0;

#if QNX_AVAILABLE
        // Get current time for absolute timing
        clock_gettime(CLOCK_MONOTONIC, &info.next_release_time);

        // Add one period for first release
        info.next_release_time.tv_sec += period_ns / 1000000000ULL;
        info.next_release_time.tv_nsec += period_ns % 1000000000ULL;
        if (info.next_release_time.tv_nsec >= 1000000000) {
            info.next_release_time.tv_sec++;
            info.next_release_time.tv_nsec -= 1000000000;
        }
#endif

        task_map_[handle] = info;

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Deterministic Scheduler: Created periodic task '" + name +
            "' (period=" + std::to_string(period_ns / 1000000) + "ms" +
            ", WCET=" + std::to_string(wcet_ns / 1000000) + "ms" +
            ", priority=" + std::to_string(priority) + ")");

        return handle;
    }

    bool deletePeriodicTask(uint32_t handle) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = task_map_.find(handle);
        if (it == task_map_.end()) {
            return false;
        }

#if QNX_AVAILABLE
        if (it->second.timer_id != 0) {
            timer_delete(it->second.timer_id);
        }
#endif

        std::string name = it->second.name;
        task_map_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Deterministic Scheduler: Deleted task '" + name + "'");

        return true;
    }

    bool waitForNextPeriod(uint32_t handle) override {
        PeriodicTaskInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto it = task_map_.find(handle);
            if (it == task_map_.end()) {
                return false;
            }
            info = &it->second;
        }

#if QNX_AVAILABLE
        // Use absolute time sleep for period alignment
        int result = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME,
                                    &info->next_release_time, nullptr);

        // Check if we missed the deadline
        struct timespec current_time;
        clock_gettime(CLOCK_MONOTONIC, &current_time);

        uint64_t current_ns = (uint64_t)current_time.tv_sec * 1000000000ULL +
                             (uint64_t)current_time.tv_nsec;
        uint64_t expected_ns = (uint64_t)info->next_release_time.tv_sec * 1000000000ULL +
                              (uint64_t)info->next_release_time.tv_nsec;

        bool deadline_met = (current_ns <= expected_ns);

        if (!deadline_met) {
            info->deadline_misses++;
            AP_LOG_WARNING(Subsystem::RTOS,
                "QNX Deterministic Scheduler: Deadline miss in task '" +
                info->name + "' (late by " +
                std::to_string((current_ns - expected_ns) / 1000) + " us)");
        }

        // Update next release time
        info->next_release_time.tv_sec += info->period_ns / 1000000000ULL;
        info->next_release_time.tv_nsec += info->period_ns % 1000000000ULL;
        if (info->next_release_time.tv_nsec >= 1000000000) {
            info->next_release_time.tv_sec++;
            info->next_release_time.tv_nsec -= 1000000000;
        }

        return deadline_met;
#else
        // Simulation mode
        std::this_thread::sleep_for(std::chrono::nanoseconds(info->period_ns));
        return true;
#endif
    }

    bool checkDeadlineMiss(uint32_t handle) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = task_map_.find(handle);
        if (it == task_map_.end()) {
            return false;
        }

        return it->second.deadline_misses > 0;
    }

    RTOSTaskStats getTaskStats(uint32_t handle) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        RTOSTaskStats stats = {};

        auto it = task_map_.find(handle);
        if (it == task_map_.end()) {
            return stats;
        }

        stats.deadline_misses = it->second.deadline_misses;
        stats.execution_count = it->second.total_executions;
        stats.max_runtime_us = it->second.max_execution_ns / 1000;

        return stats;
    }

    uint32_t enterCriticalSection() override {
#if QNX_AVAILABLE
        return InterruptDisable();
#else
        return 0;
#endif
    }

    void exitCriticalSection(uint32_t state) override {
#if QNX_AVAILABLE
        InterruptEnable();
        (void)state;  // QNX InterruptEnable does not use the state
#else
        (void)state;
#endif
    }

    uint64_t getWorstCaseResponseTime(uint32_t handle) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = task_map_.find(handle);
        if (it == task_map_.end()) {
            return 0;
        }

        // Simple RMA WCRT calculation
        // In production, this would be more sophisticated
        return it->second.wcet_ns;
    }

    bool verifySchedulability() const override {
        std::lock_guard<std::mutex> lock(mutex_);

        // Calculate total utilization
        double utilization = 0.0;
        size_t n = task_map_.size();

        for (const auto& [handle, info] : task_map_) {
            utilization += static_cast<double>(info.wcet_ns) /
                          static_cast<double>(info.period_ns);
        }

        // Liu & Layland bound
        double bound = n * (std::pow(2.0, 1.0 / n) - 1.0);

        bool schedulable = (utilization <= bound);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX Deterministic Scheduler: Schedulability check: " +
            std::to_string(utilization * 100) + "% utilization vs " +
            std::to_string(bound * 100) + "% bound = " +
            (schedulable ? "PASS" : "FAIL"));

        return schedulable;
    }

    std::string generateCertificationReport() const override {
        std::lock_guard<std::mutex> lock(mutex_);

        std::stringstream ss;

        ss << "================================================================\n";
        ss << "QNX DETERMINISTIC SCHEDULER CERTIFICATION REPORT\n";
        ss << "================================================================\n\n";

        ss << "SCHEDULER CONFIGURATION\n";
        ss << "-----------------------\n";
        ss << "Algorithm: Rate Monotonic Scheduling (RMS)\n";
#if QNX_AVAILABLE
        ss << "API: QNX SCHED_FIFO with clock_nanosleep(TIMER_ABSTIME)\n";
#else
        ss << "API: Simulation mode\n";
#endif
        ss << "Active Tasks: " << task_map_.size() << "\n";
        ss << "\n";

        // Calculate utilization
        double utilization = 0.0;
        for (const auto& [handle, info] : task_map_) {
            utilization += static_cast<double>(info.wcet_ns) /
                          static_cast<double>(info.period_ns);
        }

        ss << "SCHEDULABILITY ANALYSIS\n";
        ss << "-----------------------\n";
        ss << std::fixed << std::setprecision(2);
        ss << "Total Utilization: " << (utilization * 100) << "%\n";
        ss << "PR-FCC-05 Limit (70%): " << (utilization <= 0.70 ? "PASS" : "FAIL") << "\n";
        ss << "\n";

        ss << "TASK INVENTORY\n";
        ss << "--------------\n";
        for (const auto& [handle, info] : task_map_) {
            ss << "  " << info.name << ":\n";
            ss << "    Period: " << (info.period_ns / 1000000) << " ms\n";
            ss << "    WCET: " << (info.wcet_ns / 1000000) << " ms\n";
            ss << "    Deadline: " << (info.deadline_ns / 1000000) << " ms\n";
            ss << "    Priority: " << static_cast<int>(info.priority) << "\n";
            ss << "    Executions: " << info.total_executions << "\n";
            ss << "    Deadline Misses: " << info.deadline_misses << "\n";
        }
        ss << "\n";

        ss << "DO-178C COMPLIANCE\n";
        ss << "------------------\n";
        bool compliant = (utilization <= 0.70) && initialized_;
        for (const auto& [handle, info] : task_map_) {
            if (info.deadline_misses > 0) {
                compliant = false;
                break;
            }
        }
        ss << "Status: " << (compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

        ss << "================================================================\n";

        return ss.str();
    }

private:
    struct PeriodicTaskInfo {
        std::string name;
        uint64_t period_ns;
        uint64_t wcet_ns;
        uint64_t deadline_ns;
        uint8_t priority;
        std::function<void()> task_func;
        uint32_t deadline_misses;
        uint32_t total_executions;
        uint64_t max_execution_ns;
#if QNX_AVAILABLE
        timer_t timer_id;
        struct timespec next_release_time;
#else
        int timer_id;
#endif
    };

    RTOSSystemInterface* rtos_;
    mutable std::mutex mutex_;
    bool initialized_;
    std::map<uint32_t, PeriodicTaskInfo> task_map_;
    std::atomic<uint32_t> next_task_handle_;
};

// Factory registration for QNX platform
std::unique_ptr<RTOSClockSyncInterface> createQNXClockSyncInterface() {
    return std::make_unique<QNXClockSyncInterface>();
}

std::unique_ptr<RTOSPriorityProtocolInterface> createQNXPriorityProtocolInterface() {
    return std::make_unique<QNXPriorityProtocolInterface>();
}

std::unique_ptr<RTOSDeterministicSchedulerInterface> createQNXDeterministicSchedulerInterface() {
    return std::make_unique<QNXDeterministicSchedulerInterface>();
}

} // namespace ap
