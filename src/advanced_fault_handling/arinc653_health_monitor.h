#ifndef ARINC653_HEALTH_MONITOR_H
#define ARINC653_HEALTH_MONITOR_H

#include <cstdint>
#include <string>
#include <vector>
#include <memory>
#include <functional>
#include <chrono>
#include <atomic>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <map>

namespace autopilot {
namespace arinc653 {

using SystemTime = std::chrono::microseconds;
using PartitionId = uint32_t;
using ProcessId = uint32_t;

enum class HealthErrorLevel {
    MODULE,
    PARTITION,
    PROCESS
};

enum class HealthErrorCode : uint32_t {
    NO_ERROR = 0,
    DEADLINE_MISS = 1,
    APPLICATION_ERROR = 2,
    NUMERIC_ERROR = 3,
    ILLEGAL_REQUEST = 4,
    STACK_OVERFLOW = 5,
    MEMORY_VIOLATION = 6,
    HARDWARE_FAULT = 7,
    POWER_FAILURE = 8,
    WATCHDOG_TIMEOUT = 9,
    BUDGET_OVERRUN = 10,
    PARTITION_UNRESPONSIVE = 11,
    PROCESS_STUCK = 12,
    COMMUNICATION_ERROR = 13,
    CONFIG_ERROR = 14
};

enum class RecoveryAction {
    IGNORE,
    CONFIRM,
    PARTITION_RESTART,
    WARM_RESTART,
    COLD_RESTART,
    MODULE_RESTART,
    MODULE_SHUTDOWN
};

struct HealthMonitoringConfig {
    SystemTime monitoring_period{std::chrono::milliseconds(10)};
    SystemTime watchdog_timeout{std::chrono::milliseconds(100)};
    uint32_t max_consecutive_deadline_misses{3};
    uint32_t max_budget_overruns_per_period{5};
    bool enable_automatic_recovery{true};
    bool enable_detailed_logging{false};
};

struct PartitionHealthStatus {
    PartitionId partition_id;
    std::string partition_name;
    bool is_healthy;
    uint32_t consecutive_deadline_misses;
    uint32_t total_deadline_misses;
    uint32_t budget_overruns;
    SystemTime last_execution_time;
    std::chrono::steady_clock::time_point last_heartbeat;
    std::chrono::steady_clock::time_point last_check_time;
    HealthErrorCode last_error;
    RecoveryAction pending_recovery;
};

struct HealthEvent {
    std::chrono::steady_clock::time_point timestamp;
    HealthErrorLevel level;
    HealthErrorCode error_code;
    PartitionId partition_id;
    ProcessId process_id;
    std::string description;
    RecoveryAction action_taken;
    bool recovery_successful;
};

class PartitionManager;

class ActiveHealthMonitor {
public:
    using CallbackId = uint64_t;
    using HealthCallback = std::function<void(PartitionId, HealthErrorCode, const std::string&)>;
    using RecoveryCallback = std::function<bool(PartitionId, RecoveryAction)>;
    using ModuleLevelCallback = std::function<void(HealthErrorCode, const std::string&)>;

    explicit ActiveHealthMonitor(PartitionManager* partition_manager);
    ~ActiveHealthMonitor();

    ActiveHealthMonitor(const ActiveHealthMonitor&) = delete;
    ActiveHealthMonitor& operator=(const ActiveHealthMonitor&) = delete;

    bool initialize(const HealthMonitoringConfig& config);
    bool start();
    bool stop();
    bool isRunning() const { return running_.load(); }

    CallbackId registerPartitionHealthCallback(PartitionId partition_id, HealthCallback callback);
    void registerRecoveryCallback(PartitionId partition_id, RecoveryCallback callback);
    CallbackId registerModuleLevelCallback(ModuleLevelCallback callback);
    bool unregisterPartitionHealthCallback(PartitionId partition_id, CallbackId callback_id);
    bool unregisterModuleLevelCallback(CallbackId callback_id);

    void setRecoveryAction(HealthErrorLevel level, HealthErrorCode error_code,
                          RecoveryAction action);
    RecoveryAction getRecoveryAction(HealthErrorLevel level, HealthErrorCode error_code) const;

    void reportPartitionHeartbeat(PartitionId partition_id);
    void reportError(HealthErrorLevel level, HealthErrorCode error_code,
                    PartitionId partition_id, ProcessId process_id,
                    const std::string& description);

    PartitionHealthStatus getPartitionHealth(PartitionId partition_id) const;
    std::vector<PartitionHealthStatus> getAllPartitionHealth() const;
    std::vector<HealthEvent> getRecentEvents(size_t max_count = 100) const;

    void updatePartitionMetrics(PartitionId partition_id,
                               SystemTime execution_time,
                               bool deadline_met,
                               bool budget_exceeded);

    void clearPartitionHealth(PartitionId partition_id);

private:
    void monitoringThreadFunction();
    void checkAllPartitions();
    void checkPartitionHealth(PartitionId partition_id, PartitionHealthStatus& status);
    void checkWatchdogTimeout(PartitionId partition_id, PartitionHealthStatus& status);
    void executeRecoveryAction(PartitionId partition_id, RecoveryAction action);
    void invokeHealthCallbacks(PartitionId partition_id, HealthErrorCode error_code,
                              const std::string& description);
    void invokeModuleLevelCallbacks(HealthErrorCode error_code,
                                    const std::string& description);
    void logHealthEvent(const HealthEvent& event);
    RecoveryAction determineRecoveryAction(HealthErrorLevel level, HealthErrorCode error_code);

    PartitionManager* partition_manager_;
    HealthMonitoringConfig config_;

    std::atomic<bool> initialized_;
    std::atomic<bool> running_;
    std::atomic<bool> shutdown_requested_;

    std::thread monitoring_thread_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;

    std::map<PartitionId, PartitionHealthStatus> partition_health_;
    std::map<PartitionId, std::map<CallbackId, HealthCallback>> partition_callbacks_;
    std::map<PartitionId, RecoveryCallback> recovery_callbacks_;
    std::map<CallbackId, ModuleLevelCallback> module_callbacks_;
    CallbackId next_callback_id_{1};

    using ErrorKey = std::pair<HealthErrorLevel, HealthErrorCode>;
    std::map<ErrorKey, RecoveryAction> recovery_actions_;

    std::vector<HealthEvent> event_log_;
    static constexpr size_t MAX_EVENT_LOG_SIZE = 1000;
};

class PartitionRestartManager {
public:
    struct RestartStatistics {
        PartitionId partition_id;
        uint32_t warm_restart_count;
        uint32_t cold_restart_count;
        std::chrono::steady_clock::time_point last_restart_time;
        SystemTime last_restart_duration;
        bool last_restart_successful;
    };

    using PreRestartCallback = std::function<bool(PartitionId)>;
    using PostRestartCallback = std::function<void(PartitionId, bool)>;

    explicit PartitionRestartManager(PartitionManager* partition_manager);

    bool performWarmRestart(PartitionId partition_id);
    bool performColdRestart(PartitionId partition_id);
    bool performFullReset(PartitionId partition_id);

    void registerPreRestartCallback(PartitionId partition_id, PreRestartCallback callback);
    void registerPostRestartCallback(PartitionId partition_id, PostRestartCallback callback);

    RestartStatistics getRestartStatistics(PartitionId partition_id) const;
    bool isRestartInProgress(PartitionId partition_id) const;

private:
    bool stopAllProcesses(PartitionId partition_id);
    bool clearAllPorts(PartitionId partition_id);
    bool resetExecutionMetrics(PartitionId partition_id);
    bool reinitializePartition(PartitionId partition_id, bool cold_restart);
    bool verifyPartitionIntegrity(PartitionId partition_id);
    void invokePreRestartCallbacks(PartitionId partition_id);
    void invokePostRestartCallbacks(PartitionId partition_id, bool success);

    PartitionManager* partition_manager_;
    mutable std::mutex mutex_;

    std::map<PartitionId, RestartStatistics> restart_stats_;
    std::map<PartitionId, std::vector<PreRestartCallback>> pre_restart_callbacks_;
    std::map<PartitionId, std::vector<PostRestartCallback>> post_restart_callbacks_;
    std::map<PartitionId, std::atomic<bool>> restart_in_progress_;
};

class WatchdogMonitor {
public:
    struct WatchdogConfig {
        SystemTime timeout_period{std::chrono::milliseconds(50)};
        uint32_t max_missed_kicks{3};
        bool auto_recovery_enabled{true};
    };

    using TimeoutCallback = std::function<void(PartitionId, uint32_t)>;

    explicit WatchdogMonitor(ActiveHealthMonitor* health_monitor);

    bool registerPartitionWatchdog(PartitionId partition_id, const WatchdogConfig& config);
    bool unregisterPartitionWatchdog(PartitionId partition_id);

    void kickWatchdog(PartitionId partition_id);
    void setTimeoutCallback(PartitionId partition_id, TimeoutCallback callback);

    bool isWatchdogActive(PartitionId partition_id) const;
    uint32_t getMissedKicks(PartitionId partition_id) const;

    void checkAllWatchdogs();

private:
    struct WatchdogState {
        WatchdogConfig config;
        std::chrono::steady_clock::time_point last_kick;
        uint32_t missed_kicks;
        bool active;
        TimeoutCallback callback;
    };

    ActiveHealthMonitor* health_monitor_;
    mutable std::mutex mutex_;
    std::map<PartitionId, WatchdogState> watchdogs_;
};

}  // namespace arinc653
}  // namespace autopilot

#endif  // ARINC653_HEALTH_MONITOR_H
