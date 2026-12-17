#ifndef FAILOVER_DEADLINE_ENFORCER_H
#define FAILOVER_DEADLINE_ENFORCER_H

#include "ap_types.h"
#include "certification.h"
#include "rtos_integration_specification.h"
#include <atomic>
#include <chrono>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

namespace ap {

/**
 * @brief Deadline enforcement action to take when deadline is imminent or exceeded
 */
enum class DeadlineAction {
    CONTINUE,           // Continue normal operation
    WARN_APPROACHING,   // Deadline approaching, accelerate completion
    EMERGENCY_COMPLETE, // Deadline imminent, trigger emergency completion
    ABORT_AND_ESCALATE  // Deadline exceeded, abort and escalate to safe state
};

/**
 * @brief Result of deadline enforcement check
 */
struct DeadlineEnforcementResult {
    DeadlineAction action = DeadlineAction::CONTINUE;
    Milliseconds elapsed_ms = 0.0;
    Milliseconds remaining_ms = 0.0;
    double completion_percentage = 0.0;
    bool deadline_exceeded = false;
    bool emergency_triggered = false;
    std::string message;
};

/**
 * @brief Configuration for deadline enforcement behavior
 */
struct DeadlineEnforcementConfig {
    Milliseconds hard_deadline_ms = 200.0;
    Milliseconds warning_threshold_ms = 160.0;
    Milliseconds emergency_threshold_ms = 180.0;
    Milliseconds minimum_loop_interval_ms = 5.0;
    bool enable_rtos_timer = true;
    bool enable_emergency_completion = true;
    bool enable_abort_on_exceed = true;
    uint32_t max_emergency_completions_per_session = 10;
};

/**
 * @brief Callback invoked when deadline is approaching or exceeded
 * @param result Current enforcement result
 * @return True if caller should continue, false to abort immediately
 */
using DeadlineViolationCallback = std::function<bool(const DeadlineEnforcementResult&)>;

/**
 * @brief Callback for emergency completion
 * Invoked when deadline is imminent and normal bumpless transfer cannot complete in time
 */
using EmergencyCompletionCallback = std::function<void()>;

/**
 * @brief RTOS timer callback for hard deadline enforcement
 * Invoked by hardware timer when absolute deadline is exceeded
 */
using HardDeadlineCallback = std::function<void()>;

/**
 * @brief Statistics for deadline enforcement monitoring
 */
struct DeadlineEnforcementStatistics {
    uint64_t total_failovers = 0;
    uint64_t successful_within_deadline = 0;
    uint64_t warning_threshold_hits = 0;
    uint64_t emergency_completions = 0;
    uint64_t deadline_violations = 0;
    Milliseconds min_completion_time_ms = 1000.0;
    Milliseconds max_completion_time_ms = 0.0;
    Milliseconds avg_completion_time_ms = 0.0;
    Milliseconds percentile_95_ms = 0.0;
    std::chrono::steady_clock::time_point last_violation_time;

    double getSuccessRate() const {
        return total_failovers > 0 ?
            static_cast<double>(successful_within_deadline) / total_failovers : 1.0;
    }

    double getEmergencyRate() const {
        return total_failovers > 0 ?
            static_cast<double>(emergency_completions) / total_failovers : 0.0;
    }
};

/**
 * @brief Real time deadline enforcer for SR-FCC-06 200ms failover requirement
 *
 * This class provides preemptive deadline enforcement for channel failover operations.
 * Unlike passive monitoring that logs violations after the fact, this enforcer
 * actively intervenes when deadlines are imminent to ensure compliance.
 *
 * Key features:
 * 1. In loop deadline checking with configurable action thresholds
 * 2. RTOS hardware timer integration for absolute deadline enforcement
 * 3. Emergency completion callback for immediate channel switchover
 * 4. Safe state escalation when deadline cannot be met
 *
 * The enforcer implements a three tier response:
 *   0-160ms: Normal operation, no intervention
 *   160-180ms: Warning state, accelerate completion if possible
 *   180-200ms: Emergency state, trigger immediate completion
 *   >200ms: Violation state, abort and enter safe state
 *
 * Requirement: SR-FCC-06 "The system shall detect and isolate failed channels
 *              within 200ms of failure occurrence"
 *
 * DAL: A (catastrophic failure condition)
 */
class FailoverDeadlineEnforcer {
public:
    static constexpr Milliseconds SR_FCC_06_DEADLINE_MS = 200.0;
    static constexpr Milliseconds DEFAULT_WARNING_MS = 160.0;
    static constexpr Milliseconds DEFAULT_EMERGENCY_MS = 180.0;
    static constexpr Milliseconds TOLERANCE_MS = 10.0;

    FailoverDeadlineEnforcer();
    explicit FailoverDeadlineEnforcer(const DeadlineEnforcementConfig& config);
    ~FailoverDeadlineEnforcer();

    /**
     * @brief Initialize the enforcer with optional RTOS timer support
     * @param timer_interface RTOS timer interface for hardware timer (optional)
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(RTOSTimerInterface* timer_interface = nullptr);

    /**
     * @brief Start deadline enforcement for a failover operation
     * @param source_channel Channel being failed over from
     * @param target_channel Channel being failed over to
     * @param operation_description Description of the failover for logging
     * @param occurrence_time Original fault time on the steady clock
     * @return Handle for this enforcement session
     */
    uint64_t startEnforcement(int source_channel, int target_channel,
                               const std::string& operation_description = "",
                               TimePoint occurrence_time = std::chrono::steady_clock::now());

    /**
     * @brief Check deadline status and determine required action
     *
     * This method should be called within tight loops (bumpless transfer loop)
     * to determine if emergency action is needed. It is designed for minimal
     * overhead when deadline is not approaching.
     *
     * @param handle Enforcement session handle
     * @return DeadlineEnforcementResult with action to take
     */
    DeadlineEnforcementResult checkDeadline(uint64_t handle);

    /**
     * @brief End deadline enforcement and record completion
     * @param handle Enforcement session handle
     * @param success True if failover completed successfully
     * @return Final enforcement result
     */
    DeadlineEnforcementResult endEnforcement(uint64_t handle, bool success);

    /**
     * @brief Check if deadline is exceeded for the given handle
     *
     * Fast check for use in tight loops. Does not allocate or acquire locks
     * beyond what is necessary for atomic reads.
     *
     * @param handle Enforcement session handle
     * @return True if 200ms deadline has been exceeded
     */
    bool isDeadlineExceeded(uint64_t handle) const;

    /**
     * @brief Check if emergency completion threshold has been reached
     * @param handle Enforcement session handle
     * @return True if emergency completion should be triggered
     */
    bool shouldTriggerEmergency(uint64_t handle) const;

    /**
     * @brief Get elapsed time for current enforcement session
     * @param handle Enforcement session handle
     * @return Elapsed time in milliseconds
     */
    Milliseconds getElapsedTime(uint64_t handle) const;

    /**
     * @brief Get remaining time before deadline
     * @param handle Enforcement session handle
     * @return Remaining time in milliseconds (negative if exceeded)
     */
    Milliseconds getRemainingTime(uint64_t handle) const;

    /**
     * @brief Set callback for deadline violation events
     * @param callback Callback function
     */
    void setViolationCallback(DeadlineViolationCallback callback);

    /**
     * @brief Set callback for emergency completion
     * @param callback Callback function
     */
    void setEmergencyCallback(EmergencyCompletionCallback callback);

    /**
     * @brief Set callback for hard deadline exceeded (RTOS timer)
     * @param callback Callback function
     */
    void setHardDeadlineCallback(HardDeadlineCallback callback);

    /**
     * @brief Get current enforcement configuration
     * @return Current configuration
     */
    DeadlineEnforcementConfig getConfig() const;

    /**
     * @brief Update enforcement configuration
     * @param config New configuration
     */
    void setConfig(const DeadlineEnforcementConfig& config);

    /**
     * @brief Get enforcement statistics
     * @return Current statistics
     */
    DeadlineEnforcementStatistics getStatistics() const;

    /**
     * @brief Generate compliance report for SR-FCC-06
     * @return Formatted report string
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Reset statistics
     */
    void resetStatistics();

    /**
     * @brief Check if enforcer is currently tracking an active session
     * @return Number of active enforcement sessions
     */
    size_t getActiveSessionCount() const;

    /**
     * @brief Abort all active enforcement sessions
     *
     * Emergency method to clear all pending enforcements.
     * Should only be used during system reset or shutdown.
     */
    void abortAllSessions();

private:
    struct EnforcementSession {
        std::chrono::steady_clock::time_point start_time;
        int source_channel;
        int target_channel;
        std::string description;
        std::atomic<bool> emergency_triggered{false};
        std::atomic<bool> deadline_exceeded{false};
        std::atomic<bool> completed{false};
        bool rtos_timer_started = false;
    };

    void updateStatistics(Milliseconds completion_time, bool emergency, bool violation);
    bool triggerRTOSTimer(uint64_t handle);
    void cancelRTOSTimer(uint64_t handle);
    void onRTOSTimerExpired(uint64_t handle);
    std::string getTimerName(uint64_t handle) const;

    DeadlineEnforcementConfig config_;
    RTOSTimerInterface* timer_interface_;

    std::unordered_map<uint64_t, std::unique_ptr<EnforcementSession>> active_sessions_;
    DeadlineEnforcementStatistics statistics_;
    std::deque<Milliseconds> completion_times_;

    DeadlineViolationCallback violation_callback_;
    EmergencyCompletionCallback emergency_callback_;
    HardDeadlineCallback hard_deadline_callback_;

    std::atomic<uint64_t> next_handle_{1};
    mutable std::mutex mutex_;

    bool initialized_;
    static constexpr size_t COMPLETION_HISTORY_SIZE = 100;
};

/**
 * @brief RAII guard for deadline enforcement
 *
 * Ensures deadline enforcement is properly ended even if an exception occurs
 * or early return is taken.
 */
class DeadlineEnforcementGuard {
public:
    DeadlineEnforcementGuard(FailoverDeadlineEnforcer& enforcer,
                             int source_channel, int target_channel,
                             const std::string& description = "");
    ~DeadlineEnforcementGuard();

    DeadlineEnforcementGuard(const DeadlineEnforcementGuard&) = delete;
    DeadlineEnforcementGuard& operator=(const DeadlineEnforcementGuard&) = delete;

    /**
     * @brief Check deadline and get required action
     * @return Current enforcement result
     */
    DeadlineEnforcementResult check();

    /**
     * @brief Check if emergency completion should be triggered
     * @return True if emergency completion needed
     */
    bool shouldEmergencyComplete() const;

    /**
     * @brief Check if deadline has been exceeded
     * @return True if deadline exceeded
     */
    bool isExceeded() const;

    /**
     * @brief Get remaining time before deadline
     * @return Remaining time in milliseconds
     */
    Milliseconds remainingMs() const;

    /**
     * @brief Mark the guarded operation as successful
     */
    void markSuccess();

    /**
     * @brief Get the enforcement handle
     * @return Handle for this session
     */
    uint64_t handle() const { return handle_; }

private:
    FailoverDeadlineEnforcer& enforcer_;
    uint64_t handle_;
    bool success_;
};

} // namespace ap

AP_REQUIREMENT_TRACE("SR-FCC-06",
    "Real time 200ms deadline enforcement for channel isolation");
AP_REQUIREMENT_TRACE("CR-PT-01",
    "Cycle time constraints enforcement for safe flight control");
AP_REQUIREMENT_TRACE("CR-PT-05",
    "WCET analysis integration for time critical functions");

#endif // FAILOVER_DEADLINE_ENFORCER_H
