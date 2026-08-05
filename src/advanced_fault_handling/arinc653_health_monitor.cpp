#include "arinc653_health_monitor.h"
#include "arinc653_partition_manager.h"
#include <algorithm>
#include <sstream>

namespace autopilot {
namespace arinc653 {

ActiveHealthMonitor::ActiveHealthMonitor(PartitionManager* partition_manager)
    : partition_manager_(partition_manager)
    , initialized_(false)
    , running_(false)
    , shutdown_requested_(false) {

    event_log_.reserve(MAX_EVENT_LOG_SIZE);
}

ActiveHealthMonitor::~ActiveHealthMonitor() {
    stop();
}

bool ActiveHealthMonitor::initialize(const HealthMonitoringConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_.load()) {
        return false;
    }

    config_ = config;

    recovery_actions_[{HealthErrorLevel::PROCESS, HealthErrorCode::DEADLINE_MISS}] = RecoveryAction::CONFIRM;
    recovery_actions_[{HealthErrorLevel::PROCESS, HealthErrorCode::APPLICATION_ERROR}] = RecoveryAction::CONFIRM;
    recovery_actions_[{HealthErrorLevel::PROCESS, HealthErrorCode::NUMERIC_ERROR}] = RecoveryAction::CONFIRM;
    recovery_actions_[{HealthErrorLevel::PROCESS, HealthErrorCode::ILLEGAL_REQUEST}] = RecoveryAction::CONFIRM;
    recovery_actions_[{HealthErrorLevel::PROCESS, HealthErrorCode::STACK_OVERFLOW}] = RecoveryAction::PARTITION_RESTART;
    recovery_actions_[{HealthErrorLevel::PROCESS, HealthErrorCode::MEMORY_VIOLATION}] = RecoveryAction::PARTITION_RESTART;

    recovery_actions_[{HealthErrorLevel::PARTITION, HealthErrorCode::DEADLINE_MISS}] = RecoveryAction::PARTITION_RESTART;
    recovery_actions_[{HealthErrorLevel::PARTITION, HealthErrorCode::BUDGET_OVERRUN}] = RecoveryAction::WARM_RESTART;
    recovery_actions_[{HealthErrorLevel::PARTITION, HealthErrorCode::WATCHDOG_TIMEOUT}] = RecoveryAction::PARTITION_RESTART;
    recovery_actions_[{HealthErrorLevel::PARTITION, HealthErrorCode::PARTITION_UNRESPONSIVE}] = RecoveryAction::COLD_RESTART;
    recovery_actions_[{HealthErrorLevel::PARTITION, HealthErrorCode::CONFIG_ERROR}] = RecoveryAction::PARTITION_RESTART;

    recovery_actions_[{HealthErrorLevel::MODULE, HealthErrorCode::HARDWARE_FAULT}] = RecoveryAction::MODULE_RESTART;
    recovery_actions_[{HealthErrorLevel::MODULE, HealthErrorCode::POWER_FAILURE}] = RecoveryAction::MODULE_SHUTDOWN;
    recovery_actions_[{HealthErrorLevel::MODULE, HealthErrorCode::CONFIG_ERROR}] = RecoveryAction::MODULE_RESTART;

    initialized_.store(true);
    return true;
}

bool ActiveHealthMonitor::start() {
    if (!initialized_.load()) {
        return false;
    }

    if (running_.load()) {
        return true;
    }

    shutdown_requested_.store(false);
    running_.store(true);

    monitoring_thread_ = std::thread(&ActiveHealthMonitor::monitoringThreadFunction, this);

    return true;
}

bool ActiveHealthMonitor::stop() {
    if (!running_.load()) {
        return true;
    }

    shutdown_requested_.store(true);
    cv_.notify_all();

    if (monitoring_thread_.joinable()) {
        monitoring_thread_.join();
    }

    running_.store(false);
    return true;
}

ActiveHealthMonitor::CallbackId ActiveHealthMonitor::registerPartitionHealthCallback(
    PartitionId partition_id, HealthCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    const CallbackId callback_id = next_callback_id_++;
    partition_callbacks_[partition_id][callback_id] = std::move(callback);
    return callback_id;
}

void ActiveHealthMonitor::registerRecoveryCallback(PartitionId partition_id,
                                                  RecoveryCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    recovery_callbacks_[partition_id] = std::move(callback);
}

ActiveHealthMonitor::CallbackId ActiveHealthMonitor::registerModuleLevelCallback(
    ModuleLevelCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    const CallbackId callback_id = next_callback_id_++;
    module_callbacks_[callback_id] = std::move(callback);
    return callback_id;
}

bool ActiveHealthMonitor::unregisterPartitionHealthCallback(PartitionId partition_id,
                                                            CallbackId callback_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto partition_it = partition_callbacks_.find(partition_id);
    if (partition_it == partition_callbacks_.end()) {
        return false;
    }

    const bool removed = partition_it->second.erase(callback_id) > 0;
    if (partition_it->second.empty()) {
        partition_callbacks_.erase(partition_it);
    }
    return removed;
}

bool ActiveHealthMonitor::unregisterModuleLevelCallback(CallbackId callback_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    return module_callbacks_.erase(callback_id) > 0;
}

void ActiveHealthMonitor::setRecoveryAction(HealthErrorLevel level,
                                           HealthErrorCode error_code,
                                           RecoveryAction action) {
    std::lock_guard<std::mutex> lock(mutex_);
    recovery_actions_[{level, error_code}] = action;
}

RecoveryAction ActiveHealthMonitor::getRecoveryAction(HealthErrorLevel level,
                                                     HealthErrorCode error_code) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = recovery_actions_.find({level, error_code});
    if (it != recovery_actions_.end()) {
        return it->second;
    }
    return RecoveryAction::IGNORE;
}

void ActiveHealthMonitor::reportPartitionHeartbeat(PartitionId partition_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto [it, inserted] = partition_health_.try_emplace(partition_id);
    auto& status = it->second;
    if (inserted) {
        status.partition_id = partition_id;
        status.is_healthy = true;
        status.last_error = HealthErrorCode::NO_ERROR;
        status.pending_recovery = RecoveryAction::IGNORE;
    }
    status.last_heartbeat = std::chrono::steady_clock::now();
    status.consecutive_deadline_misses = 0;
}

void ActiveHealthMonitor::reportError(HealthErrorLevel level,
                                     HealthErrorCode error_code,
                                     PartitionId partition_id,
                                     ProcessId process_id,
                                     const std::string& description) {
    std::lock_guard<std::mutex> lock(mutex_);

    HealthEvent event;
    event.timestamp = std::chrono::steady_clock::now();
    event.level = level;
    event.error_code = error_code;
    event.partition_id = partition_id;
    event.process_id = process_id;
    event.description = description;

    auto action = determineRecoveryAction(level, error_code);
    event.action_taken = action;
    event.recovery_successful = false;

    if (level == HealthErrorLevel::PARTITION || level == HealthErrorLevel::PROCESS) {
        auto [it, inserted] = partition_health_.try_emplace(partition_id);
        auto& status = it->second;
        if (inserted) {
            status.partition_id = partition_id;
        }
        status.last_error = error_code;
        status.is_healthy = false;
        status.pending_recovery = action;
    }

    logHealthEvent(event);

    if (config_.enable_automatic_recovery && action != RecoveryAction::IGNORE) {
        executeRecoveryAction(partition_id, action);
    }

    if (level == HealthErrorLevel::PARTITION || level == HealthErrorLevel::PROCESS) {
        invokeHealthCallbacks(partition_id, error_code, description);
    }
    if (level == HealthErrorLevel::MODULE) {
        invokeModuleLevelCallbacks(error_code, description);
    }
}

PartitionHealthStatus ActiveHealthMonitor::getPartitionHealth(PartitionId partition_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = partition_health_.find(partition_id);
    if (it != partition_health_.end()) {
        return it->second;
    }

    PartitionHealthStatus empty_status{};
    empty_status.partition_id = partition_id;
    empty_status.is_healthy = true;
    return empty_status;
}

std::vector<PartitionHealthStatus> ActiveHealthMonitor::getAllPartitionHealth() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<PartitionHealthStatus> result;
    result.reserve(partition_health_.size());

    for (const auto& [id, status] : partition_health_) {
        result.push_back(status);
    }

    return result;
}

std::vector<HealthEvent> ActiveHealthMonitor::getRecentEvents(size_t max_count) const {
    std::lock_guard<std::mutex> lock(mutex_);

    size_t count = std::min(max_count, event_log_.size());
    if (count == 0) {
        return {};
    }

    auto start_it = event_log_.end() - count;
    return std::vector<HealthEvent>(start_it, event_log_.end());
}

void ActiveHealthMonitor::updatePartitionMetrics(PartitionId partition_id,
                                                SystemTime execution_time,
                                                bool deadline_met,
                                                bool budget_exceeded) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto [it, inserted] = partition_health_.try_emplace(partition_id);
    auto& status = it->second;
    if (inserted) {
        status.partition_id = partition_id;
        status.is_healthy = true;
        status.last_error = HealthErrorCode::NO_ERROR;
        status.pending_recovery = RecoveryAction::IGNORE;
    }
    status.partition_id = partition_id;
    status.last_execution_time = execution_time;
    status.last_check_time = std::chrono::steady_clock::now();

    if (!deadline_met) {
        status.consecutive_deadline_misses++;
        status.total_deadline_misses++;

        if (status.consecutive_deadline_misses >= config_.max_consecutive_deadline_misses) {
            status.is_healthy = false;
            status.pending_recovery = RecoveryAction::PARTITION_RESTART;

            std::stringstream ss;
            ss << "Partition " << partition_id << " exceeded maximum consecutive deadline misses ("
               << status.consecutive_deadline_misses << ")";

            HealthEvent event;
            event.timestamp = std::chrono::steady_clock::now();
            event.level = HealthErrorLevel::PARTITION;
            event.error_code = HealthErrorCode::DEADLINE_MISS;
            event.partition_id = partition_id;
            event.description = ss.str();
            event.action_taken = RecoveryAction::PARTITION_RESTART;

            logHealthEvent(event);
            invokeHealthCallbacks(partition_id, HealthErrorCode::DEADLINE_MISS, ss.str());
        }
    } else {
        status.consecutive_deadline_misses = 0;
    }

    if (budget_exceeded) {
        status.budget_overruns++;

        if (status.budget_overruns >= config_.max_budget_overruns_per_period) {
            status.is_healthy = false;

            std::stringstream ss;
            ss << "Partition " << partition_id << " exceeded budget overrun threshold ("
               << status.budget_overruns << ")";

            invokeHealthCallbacks(partition_id, HealthErrorCode::BUDGET_OVERRUN, ss.str());
        }
    }

    status.last_heartbeat = std::chrono::steady_clock::now();
}

void ActiveHealthMonitor::clearPartitionHealth(PartitionId partition_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = partition_health_.find(partition_id);
    if (it != partition_health_.end()) {
        it->second.is_healthy = true;
        it->second.consecutive_deadline_misses = 0;
        it->second.budget_overruns = 0;
        it->second.last_error = HealthErrorCode::NO_ERROR;
        it->second.pending_recovery = RecoveryAction::IGNORE;
        invokeHealthCallbacks(partition_id, HealthErrorCode::NO_ERROR,
                              "Partition health cleared");
    }
}

void ActiveHealthMonitor::monitoringThreadFunction() {
    while (!shutdown_requested_.load()) {
        checkAllPartitions();

        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait_for(lock, config_.monitoring_period, [this] {
            return shutdown_requested_.load();
        });
    }
}

void ActiveHealthMonitor::checkAllPartitions() {
    std::lock_guard<std::mutex> lock(mutex_);

    auto now = std::chrono::steady_clock::now();

    for (auto& [partition_id, status] : partition_health_) {
        checkPartitionHealth(partition_id, status);
        checkWatchdogTimeout(partition_id, status);
        status.last_check_time = now;
    }
}

void ActiveHealthMonitor::checkPartitionHealth(PartitionId partition_id,
                                              PartitionHealthStatus& status) {
    if (status.pending_recovery != RecoveryAction::IGNORE && config_.enable_automatic_recovery) {
        executeRecoveryAction(partition_id, status.pending_recovery);
        status.pending_recovery = RecoveryAction::IGNORE;
    }
}

void ActiveHealthMonitor::checkWatchdogTimeout(PartitionId partition_id,
                                              PartitionHealthStatus& status) {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<SystemTime>(now - status.last_heartbeat);

    if (elapsed > config_.watchdog_timeout && status.is_healthy) {
        status.is_healthy = false;
        status.last_error = HealthErrorCode::WATCHDOG_TIMEOUT;

        std::stringstream ss;
        ss << "Partition " << partition_id << " watchdog timeout ("
           << std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count() << "ms)";

        HealthEvent event;
        event.timestamp = now;
        event.level = HealthErrorLevel::PARTITION;
        event.error_code = HealthErrorCode::WATCHDOG_TIMEOUT;
        event.partition_id = partition_id;
        event.description = ss.str();

        auto action = determineRecoveryAction(HealthErrorLevel::PARTITION,
                                             HealthErrorCode::WATCHDOG_TIMEOUT);
        event.action_taken = action;
        status.pending_recovery = action;

        logHealthEvent(event);
        invokeHealthCallbacks(partition_id, HealthErrorCode::WATCHDOG_TIMEOUT, ss.str());
    }
}

void ActiveHealthMonitor::executeRecoveryAction(PartitionId partition_id, RecoveryAction action) {
    if (action == RecoveryAction::IGNORE || action == RecoveryAction::CONFIRM) {
        return;
    }

    auto it = recovery_callbacks_.find(partition_id);
    if (it != recovery_callbacks_.end() && it->second) {
        bool handled = it->second(partition_id, action);
        if (handled) {
            return;
        }
    }

    if (!partition_manager_) {
        return;
    }

    switch (action) {
        case RecoveryAction::PARTITION_RESTART:
        case RecoveryAction::WARM_RESTART:
            partition_manager_->restart_partition(partition_id);
            break;

        case RecoveryAction::COLD_RESTART:
            partition_manager_->stop_partition(partition_id);
            partition_manager_->start_partition(partition_id);
            break;

        case RecoveryAction::MODULE_RESTART:
        case RecoveryAction::MODULE_SHUTDOWN:
            break;

        default:
            break;
    }
}

void ActiveHealthMonitor::invokeHealthCallbacks(PartitionId partition_id,
                                               HealthErrorCode error_code,
                                               const std::string& description) {
    auto it = partition_callbacks_.find(partition_id);
    if (it == partition_callbacks_.end()) {
        return;
    }

    for (const auto& [callback_id, callback] : it->second) {
        (void)callback_id;
        if (callback) {
            callback(partition_id, error_code, description);
        }
    }
}

void ActiveHealthMonitor::invokeModuleLevelCallbacks(HealthErrorCode error_code,
                                                     const std::string& description) {
    for (const auto& [callback_id, callback] : module_callbacks_) {
        (void)callback_id;
        if (callback) {
            callback(error_code, description);
        }
    }
}

void ActiveHealthMonitor::logHealthEvent(const HealthEvent& event) {
    if (event_log_.size() >= MAX_EVENT_LOG_SIZE) {
        event_log_.erase(event_log_.begin(), event_log_.begin() + MAX_EVENT_LOG_SIZE / 4);
    }
    event_log_.push_back(event);
}

RecoveryAction ActiveHealthMonitor::determineRecoveryAction(HealthErrorLevel level,
                                                           HealthErrorCode error_code) {
    auto it = recovery_actions_.find({level, error_code});
    if (it != recovery_actions_.end()) {
        return it->second;
    }

    switch (level) {
        case HealthErrorLevel::PROCESS:
            return RecoveryAction::CONFIRM;
        case HealthErrorLevel::PARTITION:
            return RecoveryAction::PARTITION_RESTART;
        case HealthErrorLevel::MODULE:
            return RecoveryAction::MODULE_RESTART;
    }

    return RecoveryAction::IGNORE;
}

PartitionRestartManager::PartitionRestartManager(PartitionManager* partition_manager)
    : partition_manager_(partition_manager) {
}

bool PartitionRestartManager::performWarmRestart(PartitionId partition_id) {
    if (!partition_manager_) {
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (restart_in_progress_[partition_id].load()) {
            return false;
        }
        restart_in_progress_[partition_id].store(true);
    }

    auto start_time = std::chrono::steady_clock::now();
    bool success = false;

    invokePreRestartCallbacks(partition_id);

    if (!stopAllProcesses(partition_id)) {
        goto cleanup;
    }

    if (!clearAllPorts(partition_id)) {
        goto cleanup;
    }

    if (!resetExecutionMetrics(partition_id)) {
        goto cleanup;
    }

    if (!reinitializePartition(partition_id, false)) {
        goto cleanup;
    }

    if (!verifyPartitionIntegrity(partition_id)) {
        goto cleanup;
    }

    success = true;

cleanup:
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<SystemTime>(end_time - start_time);

    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto& stats = restart_stats_[partition_id];
        stats.partition_id = partition_id;
        stats.warm_restart_count++;
        stats.last_restart_time = end_time;
        stats.last_restart_duration = duration;
        stats.last_restart_successful = success;

        restart_in_progress_[partition_id].store(false);
    }

    invokePostRestartCallbacks(partition_id, success);

    return success;
}

bool PartitionRestartManager::performColdRestart(PartitionId partition_id) {
    if (!partition_manager_) {
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (restart_in_progress_[partition_id].load()) {
            return false;
        }
        restart_in_progress_[partition_id].store(true);
    }

    auto start_time = std::chrono::steady_clock::now();
    bool success = false;

    invokePreRestartCallbacks(partition_id);

    if (!stopAllProcesses(partition_id)) {
        goto cleanup;
    }

    if (!clearAllPorts(partition_id)) {
        goto cleanup;
    }

    if (!resetExecutionMetrics(partition_id)) {
        goto cleanup;
    }

    if (!reinitializePartition(partition_id, true)) {
        goto cleanup;
    }

    if (!verifyPartitionIntegrity(partition_id)) {
        goto cleanup;
    }

    success = true;

cleanup:
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<SystemTime>(end_time - start_time);

    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto& stats = restart_stats_[partition_id];
        stats.partition_id = partition_id;
        stats.cold_restart_count++;
        stats.last_restart_time = end_time;
        stats.last_restart_duration = duration;
        stats.last_restart_successful = success;

        restart_in_progress_[partition_id].store(false);
    }

    invokePostRestartCallbacks(partition_id, success);

    return success;
}

bool PartitionRestartManager::performFullReset(PartitionId partition_id) {
    partition_manager_->stop_partition(partition_id);

    return performColdRestart(partition_id);
}

void PartitionRestartManager::registerPreRestartCallback(PartitionId partition_id,
                                                        PreRestartCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    pre_restart_callbacks_[partition_id].push_back(std::move(callback));
}

void PartitionRestartManager::registerPostRestartCallback(PartitionId partition_id,
                                                         PostRestartCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    post_restart_callbacks_[partition_id].push_back(std::move(callback));
}

PartitionRestartManager::RestartStatistics
PartitionRestartManager::getRestartStatistics(PartitionId partition_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = restart_stats_.find(partition_id);
    if (it != restart_stats_.end()) {
        return it->second;
    }

    RestartStatistics empty{};
    empty.partition_id = partition_id;
    return empty;
}

bool PartitionRestartManager::isRestartInProgress(PartitionId partition_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = restart_in_progress_.find(partition_id);
    if (it != restart_in_progress_.end()) {
        return it->second.load();
    }
    return false;
}

bool PartitionRestartManager::stopAllProcesses(PartitionId partition_id) {
    auto apex = partition_manager_->get_apex_interface(partition_id);
    if (!apex) {
        return false;
    }

    for (ProcessId pid = 0; pid < 64; ++pid) {
        apex->STOP(pid);
    }

    return true;
}

bool PartitionRestartManager::clearAllPorts(PartitionId partition_id) {
    return true;
}

bool PartitionRestartManager::resetExecutionMetrics(PartitionId partition_id) {
    return true;
}

bool PartitionRestartManager::reinitializePartition(PartitionId partition_id, bool cold_restart) {
    auto result = partition_manager_->restart_partition(partition_id);
    return result == ErrorCode::NO_ERROR;
}

bool PartitionRestartManager::verifyPartitionIntegrity(PartitionId partition_id) {
    auto apex = partition_manager_->get_apex_interface(partition_id);
    if (!apex) {
        return false;
    }

    PartitionAttributes status;
    auto result = apex->GET_PARTITION_STATUS(status);

    return result == ErrorCode::NO_ERROR &&
           (status.operating_mode == PartitionOperatingMode::WARM_START ||
            status.operating_mode == PartitionOperatingMode::COLD_START);
}

void PartitionRestartManager::invokePreRestartCallbacks(PartitionId partition_id) {
    std::vector<PreRestartCallback> callbacks;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = pre_restart_callbacks_.find(partition_id);
        if (it != pre_restart_callbacks_.end()) {
            callbacks = it->second;
        }
    }

    for (const auto& callback : callbacks) {
        if (callback) {
            callback(partition_id);
        }
    }
}

void PartitionRestartManager::invokePostRestartCallbacks(PartitionId partition_id, bool success) {
    std::vector<PostRestartCallback> callbacks;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = post_restart_callbacks_.find(partition_id);
        if (it != post_restart_callbacks_.end()) {
            callbacks = it->second;
        }
    }

    for (const auto& callback : callbacks) {
        if (callback) {
            callback(partition_id, success);
        }
    }
}

WatchdogMonitor::WatchdogMonitor(ActiveHealthMonitor* health_monitor)
    : health_monitor_(health_monitor) {
}

bool WatchdogMonitor::registerPartitionWatchdog(PartitionId partition_id,
                                               const WatchdogConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    WatchdogState state;
    state.config = config;
    state.last_kick = std::chrono::steady_clock::now();
    state.missed_kicks = 0;
    state.active = true;

    watchdogs_[partition_id] = std::move(state);
    return true;
}

bool WatchdogMonitor::unregisterPartitionWatchdog(PartitionId partition_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    return watchdogs_.erase(partition_id) > 0;
}

void WatchdogMonitor::kickWatchdog(PartitionId partition_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = watchdogs_.find(partition_id);
    if (it != watchdogs_.end()) {
        it->second.last_kick = std::chrono::steady_clock::now();
        it->second.missed_kicks = 0;
    }
}

void WatchdogMonitor::setTimeoutCallback(PartitionId partition_id, TimeoutCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = watchdogs_.find(partition_id);
    if (it != watchdogs_.end()) {
        it->second.callback = std::move(callback);
    }
}

bool WatchdogMonitor::isWatchdogActive(PartitionId partition_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = watchdogs_.find(partition_id);
    return it != watchdogs_.end() && it->second.active;
}

uint32_t WatchdogMonitor::getMissedKicks(PartitionId partition_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = watchdogs_.find(partition_id);
    if (it != watchdogs_.end()) {
        return it->second.missed_kicks;
    }
    return 0;
}

void WatchdogMonitor::checkAllWatchdogs() {
    std::lock_guard<std::mutex> lock(mutex_);

    auto now = std::chrono::steady_clock::now();

    for (auto& [partition_id, state] : watchdogs_) {
        if (!state.active) {
            continue;
        }

        auto elapsed = std::chrono::duration_cast<SystemTime>(now - state.last_kick);

        if (elapsed > state.config.timeout_period) {
            state.missed_kicks++;
            state.last_kick = now;

            if (state.callback) {
                state.callback(partition_id, state.missed_kicks);
            }

            if (state.missed_kicks >= state.config.max_missed_kicks) {
                if (health_monitor_ && state.config.auto_recovery_enabled) {
                    std::stringstream ss;
                    ss << "Watchdog timeout for partition " << partition_id
                       << " after " << state.missed_kicks << " missed kicks";

                    health_monitor_->reportError(
                        HealthErrorLevel::PARTITION,
                        HealthErrorCode::WATCHDOG_TIMEOUT,
                        partition_id,
                        0,
                        ss.str()
                    );
                }

                state.missed_kicks = 0;
            }
        }
    }
}

}  // namespace arinc653
}  // namespace autopilot
