#ifndef AP_RTOS_TIME_SYNCHRONIZATION_H
#define AP_RTOS_TIME_SYNCHRONIZATION_H

/**
 * @file rtos_time_synchronization.h
 * @brief RTOS specific time synchronization interfaces for DO-178C certification
 *
 * This header defines RTOS specific hooks for clock synchronization, tick configuration,
 * priority inheritance protocols, and deterministic scheduling primitives that are
 * required for certification of timing behavior per DO-178C.
 *
 * The interfaces provide platform specific implementations for:
 *   QNX Neutrino RTOS (BlackBerry QNX)
 *   VxWorks RTOS (Wind River Systems)
 *
 * @section requirements Requirements Traceability
 *
 * This module satisfies the following requirements:
 *   DR-FCC-04: Deterministic real time scheduling with worst case execution time analysis
 *   PR-FCC-01: 20ms FCC iteration cycle time
 *   PR-FCC-02: 40ms total loop delay from sensor input to actuator command
 *   CR-PT-01: Cycle time constraints for safe flight control response
 *   CR-PT-05: Worst case execution time analysis for time critical functions
 *
 * @section dal Development Assurance Level
 *
 * DAL: A (catastrophic failure condition for flight control timing)
 */

#include "rtos_integration_specification.h"
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include <memory>

namespace ap {

/**
 * @brief RTOS platform type enumeration
 */
enum class RTOSPlatformType {
    UNKNOWN,
    QNX_NEUTRINO,      // QNX Neutrino RTOS
    VXWORKS,           // VxWorks RTOS
    SAFERTOS,          // SafeRTOS (FreeRTOS safety variant)
    INTEGRITY,         // Green Hills INTEGRITY RTOS
    LYNXOS,            // LynxOS RTOS
    SIMULATION         // Simulation/test platform
};

/**
 * @brief Clock source type for synchronization
 */
enum class RTOSClockSource {
    SYSTEM_CLOCK,      // Primary system clock
    REALTIME_CLOCK,    // Real time clock (RTC)
    MONOTONIC_CLOCK,   // Monotonic clock (cannot be adjusted)
    GPS_DISCIPLINED,   // GPS disciplined oscillator
    EXTERNAL_SYNC,     // External synchronization source (IEEE 1588 PTP)
    HARDWARE_TIMER     // Direct hardware timer
};

/**
 * @brief Priority inheritance protocol type
 */
enum class PriorityProtocolType {
    NONE,                      // No priority inheritance
    PRIORITY_INHERITANCE,      // Basic priority inheritance protocol (PIP)
    PRIORITY_CEILING,          // Priority ceiling protocol (PCP)
    IMMEDIATE_CEILING,         // Immediate priority ceiling protocol (IPCP)
    STACK_RESOURCE_POLICY      // Stack resource policy (SRP)
};

/**
 * @brief Clock synchronization status
 */
enum class ClockSyncStatus {
    SYNCHRONIZED,              // Clock is synchronized
    SYNCHRONIZING,             // Clock synchronization in progress
    UNSYNCHRONIZED,            // Clock not synchronized
    SYNC_ERROR,                // Synchronization error detected
    SOURCE_UNAVAILABLE         // Clock source unavailable
};

/**
 * @brief RTOS tick configuration parameters
 */
struct RTOSTickConfig {
    uint32_t tick_frequency_hz;        // Tick frequency in Hz (minimum 1000 recommended)
    uint32_t timer_resolution_ns;      // Timer resolution in nanoseconds
    uint32_t clock_source_frequency_hz; // Clock source frequency
    RTOSClockSource clock_source;      // Primary clock source
    bool use_tickless_idle;            // Enable tickless idle mode
    bool compensate_for_drift;         // Enable automatic drift compensation
    uint32_t drift_threshold_ppm;      // Drift threshold in parts per million
    uint32_t max_drift_correction_ns;  // Maximum drift correction per tick
};

/**
 * @brief Clock synchronization configuration
 */
struct ClockSyncConfig {
    RTOSClockSource primary_source;    // Primary clock source
    RTOSClockSource backup_source;     // Backup clock source
    uint32_t sync_interval_ms;         // Synchronization interval in milliseconds
    uint32_t max_offset_ns;            // Maximum allowed offset in nanoseconds
    uint32_t max_drift_ppm;            // Maximum allowed drift in ppm
    bool enable_ntp_sync;              // Enable NTP synchronization
    bool enable_ptp_sync;              // Enable IEEE 1588 PTP synchronization
    bool enable_gps_sync;              // Enable GPS time synchronization
    uint32_t failover_timeout_ms;      // Clock source failover timeout
};

/**
 * @brief Clock synchronization status information
 */
struct ClockSyncStatusInfo {
    ClockSyncStatus status;            // Current synchronization status
    RTOSClockSource active_source;     // Currently active clock source
    int64_t offset_ns;                 // Current offset from reference in nanoseconds
    double drift_ppm;                  // Current drift in parts per million
    uint64_t last_sync_timestamp_ns;   // Last synchronization timestamp
    uint32_t sync_failures;            // Number of synchronization failures
    uint32_t source_switches;          // Number of clock source switches
    bool is_holdover_mode;             // True if in holdover mode (source lost)
    uint32_t holdover_duration_ms;     // Duration in holdover mode
};

/**
 * @brief Deterministic timing statistics
 */
struct DeterministicTimingStats {
    uint64_t total_ticks;              // Total tick count since boot
    uint64_t missed_ticks;             // Number of missed ticks
    uint64_t late_ticks;               // Number of late ticks
    uint32_t max_tick_jitter_ns;       // Maximum observed tick jitter
    uint32_t avg_tick_jitter_ns;       // Average tick jitter
    uint32_t max_isr_latency_ns;       // Maximum ISR latency
    uint32_t avg_isr_latency_ns;       // Average ISR latency
    uint32_t max_task_switch_ns;       // Maximum context switch time
    uint32_t avg_task_switch_ns;       // Average context switch time
    double timing_accuracy_percent;    // Overall timing accuracy percentage
};

/**
 * @brief Priority inheritance statistics
 */
struct PriorityInheritanceStats {
    uint64_t total_mutex_operations;   // Total mutex operations
    uint64_t priority_boosts;          // Number of priority boosts
    uint64_t priority_inversions_prevented; // Priority inversions prevented
    uint32_t max_inheritance_chain_depth;   // Maximum inheritance chain depth
    uint32_t max_blocking_time_ns;     // Maximum blocking time observed
    uint32_t avg_blocking_time_ns;     // Average blocking time
    uint64_t deadlock_detections;      // Number of deadlock detections
    bool protocol_active;              // Priority protocol is active
};

/**
 * @brief RTOS specific clock synchronization interface
 *
 * This interface provides RTOS specific hooks for clock synchronization
 * that use native RTOS APIs instead of generic C++ threading primitives.
 *
 * DAL: A (catastrophic failure condition)
 */
class RTOSClockSyncInterface {
public:
    virtual ~RTOSClockSyncInterface() = default;

    /**
     * @brief Initialize clock synchronization subsystem
     * @param config Clock synchronization configuration
     * @return true if initialization succeeded
     */
    virtual bool initialize(const ClockSyncConfig& config) = 0;

    /**
     * @brief Configure RTOS tick parameters
     * @param tick_config Tick configuration parameters
     * @return true if configuration succeeded
     */
    virtual bool configureTickRate(const RTOSTickConfig& tick_config) = 0;

    /**
     * @brief Get current tick configuration
     * @return Current tick configuration
     */
    virtual RTOSTickConfig getTickConfig() const = 0;

    /**
     * @brief Synchronize system clock with reference source
     * @return true if synchronization succeeded
     */
    virtual bool synchronizeClock() = 0;

    /**
     * @brief Get current clock synchronization status
     * @return Clock synchronization status information
     */
    virtual ClockSyncStatusInfo getSyncStatus() const = 0;

    /**
     * @brief Get high resolution timestamp in nanoseconds
     *
     * Uses RTOS specific high resolution timer APIs for precise timing.
     * This bypasses std::chrono for certification compliance.
     *
     * @return Current timestamp in nanoseconds since epoch
     */
    virtual uint64_t getHighResolutionTimestamp() const = 0;

    /**
     * @brief Get monotonic timestamp in nanoseconds
     *
     * Returns a monotonically increasing timestamp that cannot be
     * adjusted. Used for interval measurements and deadline tracking.
     *
     * @return Monotonic timestamp in nanoseconds
     */
    virtual uint64_t getMonotonicTimestamp() const = 0;

    /**
     * @brief Convert tick count to nanoseconds
     * @param ticks Tick count
     * @return Time in nanoseconds
     */
    virtual uint64_t ticksToNanoseconds(uint32_t ticks) const = 0;

    /**
     * @brief Convert nanoseconds to tick count
     * @param ns Time in nanoseconds
     * @return Tick count
     */
    virtual uint32_t nanosecondsToTicks(uint64_t ns) const = 0;

    /**
     * @brief Register tick callback for deterministic scheduling
     *
     * The callback is called from the tick ISR context with
     * guaranteed timing per the configured tick rate.
     *
     * @param callback Tick callback function
     * @param priority Callback priority (higher = called first)
     * @return Callback handle for unregistration
     */
    virtual uint32_t registerTickCallback(std::function<void(uint64_t)> callback, uint8_t priority) = 0;

    /**
     * @brief Unregister tick callback
     * @param handle Callback handle from registerTickCallback
     * @return true if callback was unregistered
     */
    virtual bool unregisterTickCallback(uint32_t handle) = 0;

    /**
     * @brief Get deterministic timing statistics
     * @return Timing statistics for certification evidence
     */
    virtual DeterministicTimingStats getTimingStats() const = 0;

    /**
     * @brief Reset timing statistics
     */
    virtual void resetTimingStats() = 0;

    /**
     * @brief Perform clock drift compensation
     *
     * Applies drift compensation using RTOS specific clock steering APIs.
     *
     * @param correction_ns Correction value in nanoseconds (positive or negative)
     * @return true if correction was applied
     */
    virtual bool applyDriftCorrection(int64_t correction_ns) = 0;

    /**
     * @brief Switch to backup clock source
     * @return true if switch succeeded
     */
    virtual bool switchToBackupClockSource() = 0;

    /**
     * @brief Get RTOS platform type
     * @return RTOS platform type
     */
    virtual RTOSPlatformType getPlatformType() const = 0;

    /**
     * @brief Generate certification timing report
     * @return Formatted timing report for DO-178C certification
     */
    virtual std::string generateCertificationReport() const = 0;
};

/**
 * @brief RTOS specific priority inheritance protocol interface
 *
 * This interface provides RTOS specific priority inheritance using native
 * RTOS APIs (QNX pthread_mutex_setprioceiling, VxWorks semMCreate with
 * SEM_INVERSION_SAFE, etc.) instead of generic std::mutex.
 *
 * DAL: A (catastrophic failure condition for control law timing)
 */
class RTOSPriorityProtocolInterface {
public:
    virtual ~RTOSPriorityProtocolInterface() = default;

    /**
     * @brief Initialize priority protocol subsystem
     * @param protocol_type Priority protocol type
     * @return true if initialization succeeded
     */
    virtual bool initialize(PriorityProtocolType protocol_type) = 0;

    /**
     * @brief Create mutex with priority inheritance
     *
     * Uses RTOS specific APIs:
     *   QNX: pthread_mutexattr_setprotocol(PTHREAD_PRIO_INHERIT)
     *   VxWorks: semMCreate(SEM_Q_PRIORITY | SEM_INVERSION_SAFE)
     *
     * @param name Mutex name for identification
     * @param ceiling_priority Priority ceiling (for PCP/IPCP protocols)
     * @return Mutex handle or 0 on failure
     */
    virtual uint32_t createPriorityMutex(const std::string& name, uint8_t ceiling_priority) = 0;

    /**
     * @brief Delete priority mutex
     * @param handle Mutex handle
     * @return true if mutex was deleted
     */
    virtual bool deletePriorityMutex(uint32_t handle) = 0;

    /**
     * @brief Take priority mutex with timeout
     *
     * Takes mutex using RTOS specific priority inheritance.
     * If a lower priority task holds the mutex, its priority is
     * boosted to prevent priority inversion.
     *
     * @param handle Mutex handle
     * @param timeout_ns Timeout in nanoseconds (0 for no wait, UINT64_MAX for infinite)
     * @return true if mutex was acquired
     */
    virtual bool takePriorityMutex(uint32_t handle, uint64_t timeout_ns) = 0;

    /**
     * @brief Give priority mutex
     *
     * Releases mutex and restores original priority of any
     * boosted tasks.
     *
     * @param handle Mutex handle
     * @return true if mutex was released
     */
    virtual bool givePriorityMutex(uint32_t handle) = 0;

    /**
     * @brief Get current mutex owner task ID
     * @param handle Mutex handle
     * @return Task ID of owner or 0 if not owned
     */
    virtual uint32_t getMutexOwner(uint32_t handle) const = 0;

    /**
     * @brief Check if mutex is currently locked
     * @param handle Mutex handle
     * @return true if mutex is locked
     */
    virtual bool isMutexLocked(uint32_t handle) const = 0;

    /**
     * @brief Get priority ceiling for mutex
     * @param handle Mutex handle
     * @return Priority ceiling value
     */
    virtual uint8_t getPriorityCeiling(uint32_t handle) const = 0;

    /**
     * @brief Set priority ceiling for mutex
     *
     * Uses RTOS specific API:
     *   QNX: pthread_mutex_setprioceiling()
     *   VxWorks: semMGiveForce() followed by semMCreate() with new ceiling
     *
     * @param handle Mutex handle
     * @param ceiling New priority ceiling
     * @return true if ceiling was set
     */
    virtual bool setPriorityCeiling(uint32_t handle, uint8_t ceiling) = 0;

    /**
     * @brief Get current task priority
     *
     * Uses RTOS specific API:
     *   QNX: pthread_getschedparam()
     *   VxWorks: taskPriorityGet()
     *
     * @return Current task priority
     */
    virtual uint8_t getCurrentTaskPriority() const = 0;

    /**
     * @brief Get base (uninherited) task priority
     * @return Base task priority
     */
    virtual uint8_t getBaseTaskPriority() const = 0;

    /**
     * @brief Get priority inheritance statistics
     * @return Priority inheritance statistics for certification
     */
    virtual PriorityInheritanceStats getProtocolStats() const = 0;

    /**
     * @brief Reset protocol statistics
     */
    virtual void resetProtocolStats() = 0;

    /**
     * @brief Get active priority protocol type
     * @return Currently active protocol type
     */
    virtual PriorityProtocolType getActiveProtocol() const = 0;

    /**
     * @brief Generate priority protocol certification report
     * @return Formatted report for DO-178C certification
     */
    virtual std::string generateCertificationReport() const = 0;
};

/**
 * @brief RTOS specific deterministic scheduler interface
 *
 * This interface provides RTOS specific deterministic scheduling primitives
 * using native RTOS APIs for rate monotonic scheduling, deadline enforcement,
 * and sporadic servers.
 *
 * DAL: A (catastrophic failure condition)
 */
class RTOSDeterministicSchedulerInterface {
public:
    virtual ~RTOSDeterministicSchedulerInterface() = default;

    /**
     * @brief Initialize deterministic scheduler with RTOS
     * @param rtos_interface RTOS system interface
     * @return true if initialization succeeded
     */
    virtual bool initialize(RTOSSystemInterface* rtos_interface) = 0;

    /**
     * @brief Configure rate monotonic scheduler
     *
     * Uses RTOS specific APIs:
     *   QNX: sched_setscheduler(SCHED_FIFO) with priority based on period
     *   VxWorks: taskSpawn() with calculated RMS priority
     *
     * @return true if RMS was configured
     */
    virtual bool configureRateMonotonicScheduling() = 0;

    /**
     * @brief Create periodic task with guaranteed timing
     *
     * Creates a task with RTOS specific periodic execution using:
     *   QNX: timer_create() + timer_settime() with SIGEV_THREAD
     *   VxWorks: wdCreate() + tickAnnounce() callback
     *
     * @param name Task name
     * @param period_ns Period in nanoseconds
     * @param wcet_ns Worst case execution time in nanoseconds
     * @param deadline_ns Deadline in nanoseconds (0 = implicit deadline)
     * @param priority Task priority
     * @param task_func Task function
     * @return Task handle or 0 on failure
     */
    virtual uint32_t createPeriodicTask(
        const std::string& name,
        uint64_t period_ns,
        uint64_t wcet_ns,
        uint64_t deadline_ns,
        uint8_t priority,
        std::function<void()> task_func) = 0;

    /**
     * @brief Delete periodic task
     * @param handle Task handle
     * @return true if task was deleted
     */
    virtual bool deletePeriodicTask(uint32_t handle) = 0;

    /**
     * @brief Wait for next period (rate monotonic delay)
     *
     * Uses RTOS specific API:
     *   QNX: clock_nanosleep() with TIMER_ABSTIME
     *   VxWorks: taskDelay() with tick alignment
     *
     * @param handle Task handle
     * @return true if wait completed without deadline miss
     */
    virtual bool waitForNextPeriod(uint32_t handle) = 0;

    /**
     * @brief Check for deadline miss
     * @param handle Task handle
     * @return true if deadline was missed
     */
    virtual bool checkDeadlineMiss(uint32_t handle) const = 0;

    /**
     * @brief Get task execution statistics
     * @param handle Task handle
     * @return Task execution statistics
     */
    virtual RTOSTaskStats getTaskStats(uint32_t handle) const = 0;

    /**
     * @brief Enter critical section with interrupt disable
     *
     * Uses RTOS specific API:
     *   QNX: InterruptDisable() / InterruptLock()
     *   VxWorks: intLock()
     *
     * @return Previous interrupt state for restoration
     */
    virtual uint32_t enterCriticalSection() = 0;

    /**
     * @brief Exit critical section
     * @param state Previous interrupt state from enterCriticalSection
     */
    virtual void exitCriticalSection(uint32_t state) = 0;

    /**
     * @brief Get worst case response time for task
     *
     * Calculates WCRT using rate monotonic analysis with
     * actual RTOS scheduler characteristics.
     *
     * @param handle Task handle
     * @return Worst case response time in nanoseconds
     */
    virtual uint64_t getWorstCaseResponseTime(uint32_t handle) const = 0;

    /**
     * @brief Verify schedulability of task set
     * @return true if all tasks are schedulable
     */
    virtual bool verifySchedulability() const = 0;

    /**
     * @brief Generate deterministic scheduling certification report
     * @return Formatted report for DO-178C certification
     */
    virtual std::string generateCertificationReport() const = 0;
};

/**
 * @brief RTOS time synchronization factory
 *
 * Creates platform specific implementations of clock synchronization,
 * priority protocols, and deterministic scheduling interfaces.
 */
class RTOSTimeSyncFactory {
public:
    /**
     * @brief Get singleton instance
     * @return Factory instance
     */
    static RTOSTimeSyncFactory& getInstance();

    /**
     * @brief Create clock synchronization interface for platform
     * @param platform Platform type
     * @return Clock synchronization interface or nullptr
     */
    std::unique_ptr<RTOSClockSyncInterface> createClockSyncInterface(RTOSPlatformType platform);

    /**
     * @brief Create priority protocol interface for platform
     * @param platform Platform type
     * @return Priority protocol interface or nullptr
     */
    std::unique_ptr<RTOSPriorityProtocolInterface> createPriorityProtocolInterface(RTOSPlatformType platform);

    /**
     * @brief Create deterministic scheduler interface for platform
     * @param platform Platform type
     * @return Deterministic scheduler interface or nullptr
     */
    std::unique_ptr<RTOSDeterministicSchedulerInterface> createDeterministicSchedulerInterface(RTOSPlatformType platform);

    /**
     * @brief Detect current RTOS platform
     * @return Detected platform type
     */
    RTOSPlatformType detectPlatform() const;

    /**
     * @brief Get platform name string
     * @param platform Platform type
     * @return Platform name
     */
    static std::string getPlatformName(RTOSPlatformType platform);

private:
    RTOSTimeSyncFactory() = default;
    ~RTOSTimeSyncFactory() = default;
    RTOSTimeSyncFactory(const RTOSTimeSyncFactory&) = delete;
    RTOSTimeSyncFactory& operator=(const RTOSTimeSyncFactory&) = delete;
};

/**
 * @brief Integrated RTOS time synchronization manager
 *
 * Manages all RTOS specific time synchronization, priority inheritance,
 * and deterministic scheduling for DO-178C certification compliance.
 */
class RTOSTimeSynchronizationManager {
public:
    /**
     * @brief Get singleton instance
     * @return Manager instance
     */
    static RTOSTimeSynchronizationManager& getInstance();

    /**
     * @brief Initialize with detected or specified platform
     * @param platform Platform type (UNKNOWN for auto-detect)
     * @return true if initialization succeeded
     */
    bool initialize(RTOSPlatformType platform = RTOSPlatformType::UNKNOWN);

    /**
     * @brief Configure tick rate for deterministic timing
     * @param tick_config Tick configuration
     * @return true if configuration succeeded
     */
    bool configureTickRate(const RTOSTickConfig& tick_config);

    /**
     * @brief Configure clock synchronization
     * @param sync_config Clock synchronization configuration
     * @return true if configuration succeeded
     */
    bool configureClockSync(const ClockSyncConfig& sync_config);

    /**
     * @brief Configure priority inheritance protocol
     * @param protocol_type Protocol type
     * @return true if configuration succeeded
     */
    bool configurePriorityProtocol(PriorityProtocolType protocol_type);

    /**
     * @brief Get clock synchronization interface
     * @return Clock synchronization interface or nullptr
     */
    RTOSClockSyncInterface* getClockSyncInterface();

    /**
     * @brief Get priority protocol interface
     * @return Priority protocol interface or nullptr
     */
    RTOSPriorityProtocolInterface* getPriorityProtocolInterface();

    /**
     * @brief Get deterministic scheduler interface
     * @return Deterministic scheduler interface or nullptr
     */
    RTOSDeterministicSchedulerInterface* getDeterministicSchedulerInterface();

    /**
     * @brief Check if all timing requirements are met
     *
     * Verifies:
     *   PR-FCC-01: 20ms FCC cycle time
     *   PR-FCC-02: 40ms total loop delay
     *   CR-PT-01: Cycle time constraints
     *
     * @return true if requirements are met
     */
    bool verifyTimingRequirements() const;

    /**
     * @brief Get current platform type
     * @return Active platform type
     */
    RTOSPlatformType getPlatformType() const;

    /**
     * @brief Generate complete timing certification report
     * @return Formatted DO-178C certification report
     */
    std::string generateCompleteCertificationReport() const;

    /**
     * @brief Check DO-178C timing compliance
     * @return true if compliant
     */
    bool checkDO178CCompliance() const;

private:
    RTOSTimeSynchronizationManager() = default;
    ~RTOSTimeSynchronizationManager() = default;
    RTOSTimeSynchronizationManager(const RTOSTimeSynchronizationManager&) = delete;
    RTOSTimeSynchronizationManager& operator=(const RTOSTimeSynchronizationManager&) = delete;

    RTOSPlatformType platform_type_ = RTOSPlatformType::UNKNOWN;
    std::unique_ptr<RTOSClockSyncInterface> clock_sync_;
    std::unique_ptr<RTOSPriorityProtocolInterface> priority_protocol_;
    std::unique_ptr<RTOSDeterministicSchedulerInterface> deterministic_scheduler_;
    bool initialized_ = false;
};

} // namespace ap

#endif // AP_RTOS_TIME_SYNCHRONIZATION_H
