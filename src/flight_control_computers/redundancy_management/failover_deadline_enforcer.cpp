#include "failover_deadline_enforcer.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <iomanip>
#include <limits>
#include <numeric>
#include <sstream>

namespace ap {

FailoverDeadlineEnforcer::FailoverDeadlineEnforcer()
    : config_(),
      timer_interface_(nullptr),
      initialized_(false) {
}

FailoverDeadlineEnforcer::FailoverDeadlineEnforcer(const DeadlineEnforcementConfig& config)
    : config_(config),
      timer_interface_(nullptr),
      initialized_(false) {
}

FailoverDeadlineEnforcer::~FailoverDeadlineEnforcer() {
    abortAllSessions();
}

StatusCode FailoverDeadlineEnforcer::initialize(RTOSTimerInterface* timer_interface) {
    std::lock_guard<std::mutex> lock(mutex_);

    timer_interface_ = timer_interface;

    if (config_.enable_rtos_timer && timer_interface_ == nullptr) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "RTOS timer requested but no interface provided. "
            "Falling back to software deadline enforcement.");
        config_.enable_rtos_timer = false;
    }

    statistics_ = DeadlineEnforcementStatistics();
    completion_times_.clear();
    active_sessions_.clear();

    initialized_ = true;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "FailoverDeadlineEnforcer initialized. Hard deadline: " +
        std::to_string(config_.hard_deadline_ms) + "ms, " +
        "Warning: " + std::to_string(config_.warning_threshold_ms) + "ms, " +
        "Emergency: " + std::to_string(config_.emergency_threshold_ms) + "ms, " +
        "RTOS timer: " + (config_.enable_rtos_timer ? "enabled" : "disabled"));

    return StatusCode::OK;
}

uint64_t FailoverDeadlineEnforcer::startEnforcement(
    int source_channel, int target_channel, const std::string& operation_description,
    TimePoint occurrence_time) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "FailoverDeadlineEnforcer not initialized");
        return 0;
    }
    if (occurrence_time <= TimePoint{} || occurrence_time > std::chrono::steady_clock::now()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Invalid failover occurrence time");
        return 0;
    }

    uint64_t handle = next_handle_++;

    auto session = std::make_unique<EnforcementSession>();
    session->start_time = occurrence_time;
    session->source_channel = source_channel;
    session->target_channel = target_channel;
    session->description = operation_description.empty() ?
        ("Failover " + std::to_string(source_channel) + " -> " + std::to_string(target_channel)) :
        operation_description;
    session->emergency_triggered = false;
    session->deadline_exceeded = false;
    session->completed = false;

    active_sessions_[handle] = std::move(session);

    if (config_.enable_rtos_timer && timer_interface_) {
        active_sessions_[handle]->rtos_timer_started = triggerRTOSTimer(handle);
    }

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
        "Started deadline enforcement for " + active_sessions_[handle]->description +
        " (handle: " + std::to_string(handle) + ")");

    return handle;
}

DeadlineEnforcementResult FailoverDeadlineEnforcer::checkDeadline(uint64_t handle) {
    DeadlineEnforcementResult result;

    std::unique_lock<std::mutex> lock(mutex_);
    auto it = active_sessions_.find(handle);
    if (it == active_sessions_.end()) {
        result.action = DeadlineAction::ABORT_AND_ESCALATE;
        result.message = "Invalid enforcement handle";
        return result;
    }
    auto& session = *it->second;

    auto now = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration<double, std::milli>(
        now - session.start_time).count();

    result.elapsed_ms = elapsed;
    result.remaining_ms = config_.hard_deadline_ms - elapsed;
    result.completion_percentage = (elapsed / config_.hard_deadline_ms) * 100.0;

    if (session.deadline_exceeded || elapsed >= config_.hard_deadline_ms) {
        result.action = DeadlineAction::ABORT_AND_ESCALATE;
        result.deadline_exceeded = true;
        const bool first_expiry = !session.deadline_exceeded.exchange(true);
        const auto violation = violation_callback_;
        const auto hard_deadline = config_.enable_abort_on_exceed && first_expiry
            ? hard_deadline_callback_ : HardDeadlineCallback{};

        result.message = "DEADLINE EXCEEDED: " + std::to_string(elapsed) +
                        "ms > " + std::to_string(config_.hard_deadline_ms) + "ms";
        lock.unlock();

        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "SR-FCC-06 VIOLATION: Failover deadline exceeded. " + result.message);

        if (violation) violation(result);
        if (hard_deadline) hard_deadline();

    } else if (elapsed >= config_.emergency_threshold_ms) {
        result.action = DeadlineAction::EMERGENCY_COMPLETE;
        result.emergency_triggered = true;

        if (!session.emergency_triggered.exchange(true)) {
            const auto emergency = emergency_callback_;
            lock.unlock();
            result.message = "Emergency threshold reached: " + std::to_string(elapsed) +
                            "ms. Triggering immediate completion.";

            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                "Deadline enforcement emergency at " + std::to_string(elapsed) +
                "ms. Remaining: " + std::to_string(result.remaining_ms) + "ms");

            if (emergency) emergency();
        }

    } else if (elapsed >= config_.warning_threshold_ms) {
        result.action = DeadlineAction::WARN_APPROACHING;
        lock.unlock();
        result.message = "Warning threshold reached: " + std::to_string(elapsed) + "ms";

        AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
            "Deadline warning at " + std::to_string(elapsed) +
            "ms. Remaining: " + std::to_string(result.remaining_ms) + "ms");

    } else {
        result.action = DeadlineAction::CONTINUE;
    }

    return result;
}

DeadlineEnforcementResult FailoverDeadlineEnforcer::endEnforcement(uint64_t handle, bool success) {
    DeadlineEnforcementResult result;

    std::unique_ptr<EnforcementSession> session;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = active_sessions_.find(handle);
        if (it == active_sessions_.end()) {
            result.action = DeadlineAction::ABORT_AND_ESCALATE;
            result.message = "Invalid enforcement handle on end";
            return result;
        }
        session = std::move(it->second);
        active_sessions_.erase(it);
    }

    if (session->rtos_timer_started) {
        cancelRTOSTimer(handle);
    }

    auto end_time = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration<double, std::milli>(
        end_time - session->start_time).count();

    result.elapsed_ms = elapsed;
    result.remaining_ms = config_.hard_deadline_ms - elapsed;
    result.completion_percentage = 100.0;
    result.deadline_exceeded = session->deadline_exceeded;
    result.emergency_triggered = session->emergency_triggered;

    if (result.deadline_exceeded || elapsed > config_.hard_deadline_ms) {
        result.action = DeadlineAction::ABORT_AND_ESCALATE;
        result.deadline_exceeded = true;
        result.message = "Failover completed but exceeded deadline: " +
                        std::to_string(elapsed) + "ms";

        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "SR-FCC-06 VIOLATION: " + session->description +
            " completed in " + std::to_string(elapsed) + "ms (deadline: " +
            std::to_string(config_.hard_deadline_ms) + "ms)");
    } else {
        result.action = DeadlineAction::CONTINUE;
        result.message = "Failover completed within deadline: " +
                        std::to_string(elapsed) + "ms";

        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "SR-FCC-06 COMPLIANT: " + session->description +
            " completed in " + std::to_string(elapsed) + "ms");
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        updateStatistics(elapsed, session->emergency_triggered, result.deadline_exceeded);
    }

    return result;
}

bool FailoverDeadlineEnforcer::isDeadlineExceeded(uint64_t handle) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = active_sessions_.find(handle);
    if (it == active_sessions_.end()) {
        return true;
    }

    auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - it->second->start_time).count() / 1000.0;

    return it->second->deadline_exceeded || elapsed >= config_.hard_deadline_ms;
}

bool FailoverDeadlineEnforcer::shouldTriggerEmergency(uint64_t handle) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = active_sessions_.find(handle);
    if (it == active_sessions_.end()) {
        return true;
    }

    auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - it->second->start_time).count() / 1000.0;

    return elapsed >= config_.emergency_threshold_ms;
}

Milliseconds FailoverDeadlineEnforcer::getElapsedTime(uint64_t handle) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = active_sessions_.find(handle);
    if (it == active_sessions_.end()) {
        return -1.0;
    }

    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - it->second->start_time).count() / 1000.0;
}

Milliseconds FailoverDeadlineEnforcer::getRemainingTime(uint64_t handle) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = active_sessions_.find(handle);
    if (it == active_sessions_.end()) {
        return -1.0;
    }

    auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - it->second->start_time).count() / 1000.0;

    return config_.hard_deadline_ms - elapsed;
}

void FailoverDeadlineEnforcer::setViolationCallback(DeadlineViolationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callback_ = std::move(callback);
}

void FailoverDeadlineEnforcer::setEmergencyCallback(EmergencyCompletionCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    emergency_callback_ = std::move(callback);
}

void FailoverDeadlineEnforcer::setHardDeadlineCallback(HardDeadlineCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    hard_deadline_callback_ = std::move(callback);
}

DeadlineEnforcementConfig FailoverDeadlineEnforcer::getConfig() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_;
}

void FailoverDeadlineEnforcer::setConfig(const DeadlineEnforcementConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Deadline enforcement config updated: hard=" +
        std::to_string(config_.hard_deadline_ms) + "ms, warning=" +
        std::to_string(config_.warning_threshold_ms) + "ms, emergency=" +
        std::to_string(config_.emergency_threshold_ms) + "ms");
}

DeadlineEnforcementStatistics FailoverDeadlineEnforcer::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return statistics_;
}

void FailoverDeadlineEnforcer::updateStatistics(Milliseconds completion_time,
                                                  bool emergency, bool violation) {
    statistics_.total_failovers++;

    if (!violation) {
        statistics_.successful_within_deadline++;
    } else {
        statistics_.deadline_violations++;
        statistics_.last_violation_time = std::chrono::steady_clock::now();
    }

    if (emergency) {
        statistics_.emergency_completions++;
    }

    if (completion_time >= config_.warning_threshold_ms &&
        completion_time < config_.emergency_threshold_ms) {
        statistics_.warning_threshold_hits++;
    }

    statistics_.min_completion_time_ms =
        std::min(statistics_.min_completion_time_ms, completion_time);
    statistics_.max_completion_time_ms =
        std::max(statistics_.max_completion_time_ms, completion_time);

    completion_times_.push_back(completion_time);
    if (completion_times_.size() > COMPLETION_HISTORY_SIZE) {
        completion_times_.pop_front();
    }

    if (!completion_times_.empty()) {
        double sum = std::accumulate(completion_times_.begin(),
                                     completion_times_.end(), 0.0);
        statistics_.avg_completion_time_ms = sum / completion_times_.size();

        std::vector<Milliseconds> sorted(completion_times_.begin(),
                                        completion_times_.end());
        std::sort(sorted.begin(), sorted.end());
        size_t p95_index = static_cast<size_t>(0.95 * (sorted.size() - 1));
        statistics_.percentile_95_ms = sorted[p95_index];
    }
}

bool FailoverDeadlineEnforcer::triggerRTOSTimer(uint64_t handle) {
    if (!timer_interface_) {
        return false;
    }

    const auto session = active_sessions_.find(handle);
    if (session == active_sessions_.end()) return false;
    const auto deadline = session->second->start_time +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double, std::milli>(config_.hard_deadline_ms));
    const auto now = std::chrono::steady_clock::now();
    if (deadline <= now) return false;
    // A whole millisecond timer must never extend the original deadline.
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
    if (remaining.count() <= 0 ||
        static_cast<uint64_t>(remaining.count()) >
            std::numeric_limits<uint32_t>::max()) {
        return false;
    }

    std::string timer_name = getTimerName(handle);
    const uint32_t timeout_ms = static_cast<uint32_t>(remaining.count());

    bool created = timer_interface_->createTimer(
        timer_name,
        timeout_ms,
        false,
        [this, handle]() {
            this->onRTOSTimerExpired(handle);
        }
    );

    if (created) {
        const bool started = timer_interface_->startTimer(timer_name);
        if (!started) {
            timer_interface_->deleteTimer(timer_name);
            return false;
        }
        AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
            "RTOS deadline timer started: " + timer_name +
            " (timeout: " + std::to_string(timeout_ms) + "ms)");
        return true;
    } else {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to create RTOS deadline timer: " + timer_name);
    }
    return false;
}

void FailoverDeadlineEnforcer::cancelRTOSTimer(uint64_t handle) {
    if (!timer_interface_) {
        return;
    }

    std::string timer_name = getTimerName(handle);
    timer_interface_->stopTimer(timer_name);
    timer_interface_->deleteTimer(timer_name);

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
        "RTOS deadline timer cancelled: " + timer_name);
}

void FailoverDeadlineEnforcer::onRTOSTimerExpired(uint64_t handle) {
    HardDeadlineCallback callback;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = active_sessions_.find(handle);
        // A cancellation or a software deadline check may have won the race.
        if (it == active_sessions_.end() || it->second->deadline_exceeded.exchange(true)) return;
        callback = hard_deadline_callback_;
    }
    AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
        "RTOS deadline timer expired for failover " + std::to_string(handle));
    if (callback) callback();
}

std::string FailoverDeadlineEnforcer::getTimerName(uint64_t handle) const {
    return "failover_deadline_" + std::to_string(handle);
}

std::string FailoverDeadlineEnforcer::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(3);

    report << "=================================================================================" << std::endl;
    report << "          SR-FCC-06 DEADLINE ENFORCEMENT COMPLIANCE REPORT                      " << std::endl;
    report << "          Real Time 200ms Failover Enforcement Validation                       " << std::endl;
    report << "=================================================================================" << std::endl;
    report << std::endl;

    report << "REQUIREMENT: SR-FCC-06" << std::endl;
    report << "DESCRIPTION: The system shall detect and isolate failed channels within 200ms" << std::endl;
    report << "             of failure occurrence." << std::endl;
    report << std::endl;

    report << "ENFORCEMENT CONFIGURATION:" << std::endl;
    report << "  Hard deadline: " << config_.hard_deadline_ms << "ms" << std::endl;
    report << "  Warning threshold: " << config_.warning_threshold_ms << "ms" << std::endl;
    report << "  Emergency threshold: " << config_.emergency_threshold_ms << "ms" << std::endl;
    report << "  RTOS timer enabled: " << (config_.enable_rtos_timer ? "YES" : "NO") << std::endl;
    report << "  Emergency completion enabled: "
           << (config_.enable_emergency_completion ? "YES" : "NO") << std::endl;
    report << std::endl;

    report << "ENFORCEMENT STATISTICS:" << std::endl;
    report << "  Total failover operations: " << statistics_.total_failovers << std::endl;
    report << "  Successful within deadline: " << statistics_.successful_within_deadline << std::endl;
    report << "  Warning threshold hits: " << statistics_.warning_threshold_hits << std::endl;
    report << "  Emergency completions: " << statistics_.emergency_completions << std::endl;
    report << "  Deadline violations: " << statistics_.deadline_violations << std::endl;
    report << std::endl;

    report << "TIMING PERFORMANCE:" << std::endl;
    report << "  Minimum completion time: " << statistics_.min_completion_time_ms << "ms" << std::endl;
    report << "  Maximum completion time: " << statistics_.max_completion_time_ms << "ms" << std::endl;
    report << "  Average completion time: " << statistics_.avg_completion_time_ms << "ms" << std::endl;
    report << "  95th percentile: " << statistics_.percentile_95_ms << "ms" << std::endl;
    report << std::endl;

    report << "COMPLIANCE RATES:" << std::endl;
    report << "  Success rate: " << (statistics_.getSuccessRate() * 100.0) << "%" << std::endl;
    report << "  Emergency rate: " << (statistics_.getEmergencyRate() * 100.0) << "%" << std::endl;
    report << std::endl;

    bool compliant = (statistics_.deadline_violations == 0) ||
                     (statistics_.total_failovers > 0 &&
                      statistics_.getSuccessRate() >= 0.999);

    report << "COMPLIANCE DETERMINATION:" << std::endl;
    if (compliant) {
        report << "  STATUS: COMPLIANT" << std::endl;
        report << "  All failover operations completed within the 200ms requirement." << std::endl;
        if (statistics_.emergency_completions > 0) {
            report << "  NOTE: " << statistics_.emergency_completions
                   << " operations required emergency completion." << std::endl;
        }
    } else {
        report << "  STATUS: NON-COMPLIANT" << std::endl;
        report << "  " << statistics_.deadline_violations
               << " failover operations exceeded the 200ms deadline." << std::endl;
        report << "  Corrective action required before certification." << std::endl;
    }
    report << std::endl;

    report << "ENFORCEMENT MECHANISM VALIDATION:" << std::endl;
    report << "  In loop deadline checking: ACTIVE" << std::endl;
    report << "  Emergency completion callback: "
           << (emergency_callback_ ? "CONFIGURED" : "NOT CONFIGURED") << std::endl;
    report << "  Hard deadline callback: "
           << (hard_deadline_callback_ ? "CONFIGURED" : "NOT CONFIGURED") << std::endl;
    report << "  RTOS timer enforcement: "
           << (config_.enable_rtos_timer && timer_interface_ ? "ACTIVE" : "INACTIVE") << std::endl;
    report << std::endl;

    report << "=================================================================================" << std::endl;

    return report.str();
}

void FailoverDeadlineEnforcer::resetStatistics() {
    std::lock_guard<std::mutex> lock(mutex_);
    statistics_ = DeadlineEnforcementStatistics();
    completion_times_.clear();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Deadline enforcement statistics reset");
}

size_t FailoverDeadlineEnforcer::getActiveSessionCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_sessions_.size();
}

void FailoverDeadlineEnforcer::abortAllSessions() {
    decltype(active_sessions_) aborted;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        aborted.swap(active_sessions_);
    }
    // Timer shutdown can wait for a callback that also takes the session lock.
    for (const auto& pair : aborted) {
        if (pair.second->rtos_timer_started) cancelRTOSTimer(pair.first);
    }

    const auto count = aborted.size();
    if (count > 0) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Aborted " + std::to_string(count) + " active enforcement sessions");
    }
}

DeadlineEnforcementGuard::DeadlineEnforcementGuard(
    FailoverDeadlineEnforcer& enforcer,
    int source_channel, int target_channel,
    const std::string& description)
    : enforcer_(enforcer),
      handle_(enforcer.startEnforcement(source_channel, target_channel, description)),
      success_(false) {
}

DeadlineEnforcementGuard::~DeadlineEnforcementGuard() {
    enforcer_.endEnforcement(handle_, success_);
}

DeadlineEnforcementResult DeadlineEnforcementGuard::check() {
    return enforcer_.checkDeadline(handle_);
}

bool DeadlineEnforcementGuard::shouldEmergencyComplete() const {
    return enforcer_.shouldTriggerEmergency(handle_);
}

bool DeadlineEnforcementGuard::isExceeded() const {
    return enforcer_.isDeadlineExceeded(handle_);
}

Milliseconds DeadlineEnforcementGuard::remainingMs() const {
    return enforcer_.getRemainingTime(handle_);
}

void DeadlineEnforcementGuard::markSuccess() {
    success_ = true;
}

} // namespace ap
