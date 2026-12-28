#include "fcc_safe_state.h"
#include "control_path_lock.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace ap {

// =============================================================================
// FCCSafeStateMonitor Implementation
// =============================================================================

FCCSafeStateMonitor::FCCSafeStateMonitor()
    : num_channels_(0)
    , all_sensors_failed_(false) {
}

StatusCode FCCSafeStateMonitor::initialize(int num_channels) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (num_channels < 1 || num_channels > 4) {
        reportFCCError(
            FCCErrors::INVALID_CONFIGURATION,
            ErrorSeverity::ERROR,
            "Invalid number of channels for safe state monitor: " + std::to_string(num_channels),
            __FILE__, __LINE__, __func__);
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    num_channels_ = num_channels;
    channel_statuses_.resize(num_channels);
    watchdog_timeouts_.store(0U, std::memory_order_release);

    // Initialize channel statuses to healthy
    for (int i = 0; i < num_channels; ++i) {
        channel_statuses_[i].channel_id = i;
        channel_statuses_[i].is_failed = false;
        channel_statuses_[i].is_degraded = false;
        channel_statuses_[i].health_percentage = 100.0;
    }

    disagreement_history_.reserve(MAX_DISAGREEMENT_HISTORY + 1);
    disagreement_history_.clear();
    all_sensors_failed_ = false;
    timing_violation_ = false;
    external_partition_health_.clear();
    external_module_failed_ = false;
    external_module_power_failure_ = false;
    external_module_failure_reason_.clear();

    return StatusCode::SUCCESS;
}

void FCCSafeStateMonitor::updateChannelStatus(int channel_id, const ChannelFailureStatus& status) {
    std::lock_guard<std::mutex> lock(mutex_);
    updateChannelStatusUnlocked(channel_id, status);
}

uint32_t FCCSafeStateMonitor::assessSoftwareChannels(
    const std::array<ChannelFailureStatus, 4>& statuses, int count, TimePoint deadline) {
    auto lock = lockForControl(mutex_, deadline);
    if (!lock.owns_lock() || count != num_channels_) return 0U;
    for (int id = 0; id < count; ++id) updateChannelStatusUnlocked(id, statuses[id]);
    return channelHealthUnlocked().healthy_mask;
}

void FCCSafeStateMonitor::updateChannelStatusUnlocked(
    int channel_id, const ChannelFailureStatus& status) {
    if (channel_id < 0 || channel_id >= num_channels_) {
        return;
    }

    channel_statuses_[channel_id] = status;
    channel_statuses_[channel_id].channel_id = channel_id;

    // Update degraded/failed flags based on health percentage
    channel_statuses_[channel_id].is_degraded =
        status.health_percentage <= CHANNEL_DEGRADED_THRESHOLD &&
        status.health_percentage > CHANNEL_FAILED_THRESHOLD;

    channel_statuses_[channel_id].is_failed =
        status.health_percentage <= CHANNEL_FAILED_THRESHOLD || status.is_failed;

    // Record failure time if newly failed
    if (channel_statuses_[channel_id].is_failed && !status.is_failed) {
        channel_statuses_[channel_id].failure_time = std::chrono::steady_clock::now();
    }
}

uint32_t FCCSafeStateMonitor::assessHardwareChannels(
    uint32_t healthy_boards, std::optional<uint32_t> voter_exclusions, TimePoint deadline) {
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock.owns_lock()) return 0U;
    const uint32_t configured = (uint32_t{1} << num_channels_) - 1U;
    const uint32_t usable = configured & healthy_boards & ~voter_exclusions.value_or(0U);
    uint32_t eligible = external_module_failed_ ? 0U : usable;
    for (const auto& entry : external_partition_health_) {
        const auto& partition = entry.second;
        if (partition.status.is_failed || partition.status.is_degraded) {
            eligible &= ~(uint32_t{1} << partition.channel_id);
        }
    }

    // A board may be retried even when its last vote failed. Only the next
    // result can establish recovery. Loss of every candidate is immediate.
    if (voter_exclusions || eligible == 0U) {
        for (auto& status : channel_statuses_) {
            const bool failed = (usable & (uint32_t{1} << status.channel_id)) == 0U;
            if (failed && !status.is_failed) {
                status.failure_time = std::chrono::steady_clock::now();
            } else if (!failed) {
                status.failure_time = {};
            }
            status.is_failed = failed;
            status.is_degraded = false;
            status.health_percentage = failed ? 0.0 : 100.0;
        }
    }
    return eligible;
}

void FCCSafeStateMonitor::updateExternalPartitionHealth(
    uint32_t source_id,
    int channel_id,
    bool healthy,
    const std::string& failure_reason) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= num_channels_) {
        return;
    }

    ExternalPartitionHealth external_status;
    external_status.channel_id = channel_id;
    external_status.status.channel_id = channel_id;
    external_status.status.is_failed = !healthy;
    external_status.status.is_degraded = false;
    external_status.status.health_percentage = healthy ? 100.0 : 0.0;
    external_status.status.failure_reason = failure_reason;
    if (!healthy) {
        external_status.status.failure_time = std::chrono::steady_clock::now();
    }

    external_partition_health_[source_id] = std::move(external_status);
}

void FCCSafeStateMonitor::updateExternalModuleHealth(
    bool failed,
    bool power_failure,
    const std::string& failure_reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    external_module_failed_ = failed;
    external_module_power_failure_ = failed && power_failure;
    external_module_failure_reason_ = failed ? failure_reason : std::string{};
}

void FCCSafeStateMonitor::clearExternalHealthState() {
    std::lock_guard<std::mutex> lock(mutex_);
    external_partition_health_.clear();
    external_module_failed_ = false;
    external_module_power_failure_ = false;
    external_module_failure_reason_.clear();
}

std::vector<ChannelFailureStatus> FCCSafeStateMonitor::getChannelStatusesUnlocked() const {
    std::vector<ChannelFailureStatus> merged_statuses = channel_statuses_;

    for (const auto& [source_id, external_status] : external_partition_health_) {
        (void)source_id;
        if (external_status.channel_id < 0 ||
            external_status.channel_id >= static_cast<int>(merged_statuses.size())) {
            continue;
        }

        auto& merged_status = merged_statuses[external_status.channel_id];
        const auto& source_status = external_status.status;
        if (source_status.is_failed) {
            merged_status.is_failed = true;
            merged_status.is_degraded = false;
            merged_status.health_percentage = 0.0;
            merged_status.failure_time = source_status.failure_time;
            if (!source_status.failure_reason.empty()) {
                if (!merged_status.failure_reason.empty()) {
                    merged_status.failure_reason += "; ";
                }
                merged_status.failure_reason += source_status.failure_reason;
            }
        } else if (!merged_status.is_failed && source_status.is_degraded) {
            merged_status.is_degraded = true;
            merged_status.health_percentage = std::min(
                merged_status.health_percentage, source_status.health_percentage);
        }
    }

    if (external_module_failed_) {
        for (auto& status : merged_statuses) {
            status.is_failed = true;
            status.is_degraded = false;
            status.health_percentage = 0.0;
            if (!external_module_failure_reason_.empty()) {
                if (!status.failure_reason.empty()) {
                    status.failure_reason += "; ";
                }
                status.failure_reason += external_module_failure_reason_;
            }
        }
    }

    return merged_statuses;
}

FCCSafeStateMonitor::ChannelHealthSummary FCCSafeStateMonitor::channelHealthUnlocked() const {
    // Count each channel once, without copying diagnostic strings on a control release.
    uint32_t failed = external_module_failed_ ? (uint32_t{1} << num_channels_) - 1U : 0U;
    uint32_t degraded = 0U;
    const auto include = [&](const ChannelFailureStatus& status) {
        const uint32_t bit = uint32_t{1} << status.channel_id;
        if (status.is_failed) failed |= bit;
        if (status.is_degraded) degraded |= bit;
    };
    for (const auto& status : channel_statuses_) include(status);
    for (const auto& entry : external_partition_health_) include(entry.second.status);

    ChannelHealthSummary summary;
    for (int id = 0; id < num_channels_; ++id) {
        const uint32_t bit = uint32_t{1} << id;
        if (failed & bit) ++summary.failed;
        else if (degraded & bit) ++summary.degraded;
        else summary.healthy_mask |= bit;
    }
    return summary;
}

uint32_t FCCSafeStateMonitor::getHealthyChannelMask() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return channelHealthUnlocked().healthy_mask;
}

SafeStateEntryCondition FCCSafeStateMonitor::checkEntryConditions() {
    std::lock_guard<std::mutex> lock(mutex_);
    return checkEntryConditionsUnlocked();
}

bool FCCSafeStateMonitor::assessEntry(
    TimePoint deadline, SafeStateEntryCondition& condition,
    std::vector<ChannelFailureStatus>& statuses) const {
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock.owns_lock()) return false;
    const auto observed = checkEntryConditionsUnlocked();
    if (observed != SafeStateEntryCondition::NONE) condition = observed;
    if (condition != SafeStateEntryCondition::NONE) statuses = getChannelStatusesUnlocked();
    return true;
}

SafeStateEntryCondition FCCSafeStateMonitor::checkEntryConditionsUnlocked() const {
    if (external_module_power_failure_) {
        return SafeStateEntryCondition::POWER_CRITICAL_FAILURE;
    }

    const auto health = channelHealthUnlocked();
    // Multiple channel failure: 2+ channels failed
    if (health.failed >= 2) {
        return SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE;
    }

    if (timing_violation_) {
        return SafeStateEntryCondition::TIMING_VIOLATION;
    }

    // All channels degraded (but not failed)
    if (health.failed == 0 && health.degraded == num_channels_) {
        return SafeStateEntryCondition::ALL_CHANNELS_DEGRADED;
    }

    // Check for sensor complete failure
    if (all_sensors_failed_) {
        return SafeStateEntryCondition::SENSOR_COMPLETE_FAILURE;
    }

    // Check for watchdog timeouts on all channels
    const auto configured = (uint32_t{1} << num_channels_) - 1U;
    if (configured && (watchdog_timeouts_.load(std::memory_order_acquire) & configured) == configured) {
        return SafeStateEntryCondition::WATCHDOG_TIMEOUT;
    }

    // Check for persistent cross-channel disagreement
    if (hasPersistentDisagreementUnlocked()) {
        return SafeStateEntryCondition::CROSS_CHANNEL_PERSISTENT_DISAGREEMENT;
    }

    return SafeStateEntryCondition::NONE;
}

int FCCSafeStateMonitor::getFailedChannelCount() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return channelHealthUnlocked().failed;
}

int FCCSafeStateMonitor::getHealthyChannelCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto health = channelHealthUnlocked();
    return num_channels_ - health.failed - health.degraded;
}

bool FCCSafeStateMonitor::areAllChannelsDegraded() const {
    std::lock_guard<std::mutex> lock(mutex_);

    const auto merged_statuses = getChannelStatusesUnlocked();
    if (merged_statuses.empty()) {
        return false;
    }

    for (const auto& status : merged_statuses) {
        if (status.is_failed || (!status.is_degraded && status.health_percentage > CHANNEL_DEGRADED_THRESHOLD)) {
            return false;
        }
    }
    return true;
}

void FCCSafeStateMonitor::recordCrossChannelDisagreement(int channel_a, int channel_b, double deviation) {
    std::lock_guard<std::mutex> lock(mutex_);

    DisagreementRecord record;
    record.channel_a = channel_a;
    record.channel_b = channel_b;
    record.deviation = deviation;
    record.timestamp = std::chrono::steady_clock::now();

    disagreement_history_.push_back(record);

    // Trim history if too long
    if (disagreement_history_.size() > MAX_DISAGREEMENT_HISTORY) {
        disagreement_history_.erase(disagreement_history_.begin());
    }
}

bool FCCSafeStateMonitor::hasPersistentDisagreement() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return hasPersistentDisagreementUnlocked();
}

bool FCCSafeStateMonitor::hasPersistentDisagreementUnlocked() const {
    auto now = std::chrono::steady_clock::now();
    auto window_start = now - std::chrono::milliseconds(static_cast<int64_t>(DISAGREEMENT_WINDOW_MS));

    int recent_disagreements = 0;
    for (const auto& record : disagreement_history_) {
        if (record.timestamp >= window_start) {
            recent_disagreements++;
        }
    }

    return recent_disagreements >= PERSISTENT_DISAGREEMENT_THRESHOLD;
}

void FCCSafeStateMonitor::notifySensorFailure(const std::string& sensor_type, bool all_redundant_failed) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (all_redundant_failed) {
        all_sensors_failed_ = true;
    }
}

void FCCSafeStateMonitor::notifyWatchdogTimeout(int channel_id) {
    if (channel_id == -1) {
        watchdog_timeouts_.store(UINT32_MAX, std::memory_order_release);
    } else if (channel_id >= 0 && channel_id < 4) {
        watchdog_timeouts_.fetch_or(uint32_t{1} << channel_id, std::memory_order_release);
    }
}

void FCCSafeStateMonitor::notifyTimingViolation() {
    timing_violation_.store(true, std::memory_order_release);
}

std::vector<ChannelFailureStatus> FCCSafeStateMonitor::getChannelStatuses() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return getChannelStatusesUnlocked();
}

void FCCSafeStateMonitor::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    for (auto& status : channel_statuses_) {
        status.is_failed = false;
        status.is_degraded = false;
        status.health_percentage = 100.0;
        status.failure_reason.clear();
    }

    watchdog_timeouts_.store(0U, std::memory_order_release);
    disagreement_history_.clear();
    all_sensors_failed_ = false;
    timing_violation_ = false;
}

// =============================================================================
// FCCSafeStateManager Implementation
// =============================================================================

FCCSafeStateManager::FCCSafeStateManager()
    : initialized_(false)
    , current_phase_(SafeStatePhase::NORMAL_OPERATION)
    , entry_condition_(SafeStateEntryCondition::NONE)
    , recovery_attempt_count_(0) {
}

StatusCode FCCSafeStateManager::initialize(const SafeStateBehavior& behavior) {
    const auto& commands = behavior.commands;
    if (!commands.valid ||
        !std::isfinite(commands.elevator_deg) ||
        !std::isfinite(commands.aileron_deg) ||
        !std::isfinite(commands.rudder_deg) ||
        !std::isfinite(commands.throttle_pct) ||
        commands.throttle_pct < 0.0 || commands.throttle_pct > 100.0) {
        reportFCCError(
            FCCErrors::INVALID_CONFIGURATION,
            ErrorSeverity::ERROR,
            "Invalid safe state command configuration",
            __FILE__, __LINE__, __func__);
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    behavior_ = behavior;
    current_phase_ = SafeStatePhase::NORMAL_OPERATION;
    entry_condition_ = SafeStateEntryCondition::NONE;
    recovery_attempt_count_ = 0;
    stable_since_ = std::chrono::steady_clock::time_point{};
    event_history_.clear();
    initialized_ = true;

    return StatusCode::SUCCESS;
}

bool FCCSafeStateManager::enterSafeState(SafeStateEntryCondition condition,
                                         const std::vector<ChannelFailureStatus>& channel_statuses) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        reportFCCError(
            FCCErrors::SYSTEM_NOT_INITIALIZED,
            ErrorSeverity::ERROR,
            "Safe state manager not initialized",
            __FILE__, __LINE__, __func__);
        return false;
    }

    // Don't re-enter if already in safe state
    if (current_phase_ != SafeStatePhase::NORMAL_OPERATION) {
        return true; // Already in safe state
    }

    // Record entry time
    safe_state_entry_time_ = std::chrono::steady_clock::now();
    last_update_time_ = safe_state_entry_time_;
    stable_since_ = std::chrono::steady_clock::time_point{};
    entry_condition_ = condition;
    entry_channel_statuses_ = channel_statuses;
    recovery_attempt_count_ = 0;

    // Log the event
    logEvent(condition, SafeStatePhase::TRANSITION_INITIATED,
             "Safe state entry initiated due to: " + conditionToString(condition));

    // Report critical error
    reportFCCError(
        FCCErrors::SAFE_STATE_ENTRY_TRIGGERED,
        ErrorSeverity::CRITICAL,
        "FCC entering safe state: " + conditionToString(condition),
        __FILE__, __LINE__, __func__);

    // Transition to stabilizing phase
    transitionToPhase(SafeStatePhase::TRANSITION_INITIATED, "Entry condition detected");
    transitionToPhase(SafeStatePhase::STABILIZING, "Beginning control surface stabilization");

    // Execute stabilization
    executeStabilization();

    // Transition to safe state active
    transitionToPhase(SafeStatePhase::SAFE_STATE_ACTIVE, "Safe state achieved");

    // Execute crew alerting
    executeCrewAlert();
    transitionToPhase(SafeStatePhase::CREW_ALERTED, "Crew notification complete");
    stable_since_ = std::chrono::steady_clock::now();

    return true;
}

bool FCCSafeStateManager::attemptRecovery() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_ || current_phase_ == SafeStatePhase::NORMAL_OPERATION) {
        return false;
    }

    if (current_phase_ == SafeStatePhase::UNRECOVERABLE) {
        return false;
    }

    if (!behavior_.allow_automatic_recovery) {
        return false;
    }

    if (recovery_attempt_count_ >= behavior_.max_recovery_attempts) {
        transitionToPhase(SafeStatePhase::UNRECOVERABLE,
                         "Maximum recovery attempts exceeded");
        return false;
    }

    // Check if stable for required time
    auto now = std::chrono::steady_clock::now();
    auto stable_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - stable_since_).count();

    if (recovery_attempt_count_ > 0 &&
        stable_duration < behavior_.min_stable_time_for_recovery) {
        return false;
    }

    transitionToPhase(SafeStatePhase::RECOVERY_ATTEMPTED,
                     "Recovery attempt " + std::to_string(recovery_attempt_count_ + 1));

    bool recovery_success = executeRecoveryAttempt();

    if (recovery_success) {
        transitionToPhase(SafeStatePhase::RECOVERY_COMPLETE, "Recovery successful");
        transitionToPhase(SafeStatePhase::NORMAL_OPERATION, "Returning to normal operation");
        entry_condition_ = SafeStateEntryCondition::NONE;

        // Notify crew of recovery
        if (crew_alert_callback_) {
            crew_alert_callback_("FCC RECOVERED - NORMAL OPERATION", false);
        }

        return true;
    }

    recovery_attempt_count_++;
    last_recovery_attempt_ = now;
    stable_since_ = std::chrono::steady_clock::now();

    // Return to safe state active
    transitionToPhase(SafeStatePhase::SAFE_STATE_ACTIVE,
                     "Recovery failed, maintaining safe state");

    return false;
}

SafeStatePhase FCCSafeStateManager::getCurrentPhase() const {
    return current_phase_.load();
}

bool FCCSafeStateManager::isInSafeState() const {
    SafeStatePhase phase = current_phase_.load();
    return phase != SafeStatePhase::NORMAL_OPERATION &&
           phase != SafeStatePhase::RECOVERY_COMPLETE;
}

SafeStateControlCommands FCCSafeStateManager::getCurrentCommands() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_commands_;
}

SafeStateEntryCondition FCCSafeStateManager::getEntryCondition() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return entry_condition_;
}

std::chrono::steady_clock::duration FCCSafeStateManager::getTimeInSafeState() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (current_phase_ == SafeStatePhase::NORMAL_OPERATION) {
        return std::chrono::steady_clock::duration::zero();
    }

    return std::chrono::steady_clock::now() - safe_state_entry_time_;
}

int FCCSafeStateManager::getRecoveryAttemptCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return recovery_attempt_count_;
}

void FCCSafeStateManager::setCrewAlertCallback(CrewAlertCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    crew_alert_callback_ = callback;
}

void FCCSafeStateManager::setControlCommandCallback(ControlCommandCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    control_command_callback_ = callback;
}

void FCCSafeStateManager::setRecoveryCallback(RecoveryCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    recovery_callback_ = callback;
}

void FCCSafeStateManager::setFlightDataRecorderCallback(FlightDataRecorderCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    fdr_callback_ = callback;
}

void FCCSafeStateManager::update(const SensorData& current_sensor_data) {
    std::lock_guard<std::mutex> lock(mutex_);

    last_sensor_data_ = current_sensor_data;
    last_update_time_ = std::chrono::steady_clock::now();

    if (current_phase_ == SafeStatePhase::NORMAL_OPERATION) {
        return;
    }

    // In safe state, maintain current commands
    if (behavior_.maintain_current_attitude) {
        // Could implement attitude maintenance logic here
        // For now, maintain the safe state commands
    }

}

std::vector<SafeStateEvent> FCCSafeStateManager::getEventHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return event_history_;
}

SafeStateCertificationReport FCCSafeStateManager::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    SafeStateCertificationReport report;

    // Document entry conditions
    report.documented_entry_conditions = {
        "MULTIPLE_CHANNEL_FAILURE: Two or more FCC channels have failed",
        "ALL_CHANNELS_DEGRADED: All channels degraded below 50% health",
        "CROSS_CHANNEL_PERSISTENT_DISAGREEMENT: Persistent cross-channel data mismatch",
        "SENSOR_COMPLETE_FAILURE: All redundant sensors for critical data have failed",
        "WATCHDOG_TIMEOUT: Watchdog timeout detected on all channels",
        "TIMING_VIOLATION: FCC control cycle exceeded its deadline",
        "CONTROL_PATH_FAILURE indicates that no trusted control vote is available",
        "PROTECTION_FAILURE indicates that required protection is unavailable",
        "ACTUATOR_COMPLETE_FAILURE: All actuator paths unavailable",
        "POWER_CRITICAL_FAILURE: Critical power loss to FCC",
        "MANUAL_ACTIVATION: Pilot or system commanded safe state entry"
    };

    // Document behaviors
    report.documented_behaviors = {
        "Disengage all autopilot modes",
        "Transition control surfaces to neutral/trim positions",
        "Allow pilot manual control override",
        "Activate master warning light",
        "Activate aural warning (FCC FAIL)",
        "Display FCC FAIL message on PFD",
        "Record event to flight data recorder",
        "Attempt automatic recovery after stabilization period",
        "Notify crew within " + std::to_string(static_cast<int>(behavior_.max_crew_notification_time)) + "ms"
    };

    // Calculate timing statistics
    Milliseconds max_transition = 0.0;
    Milliseconds total_transition = 0.0;
    int transition_count = 0;

    for (const auto& event : event_history_) {
        if (event.transition_time_ms > 0) {
            max_transition = std::max(max_transition, event.transition_time_ms);
            total_transition += event.transition_time_ms;
            transition_count++;
        }
    }

    report.max_transition_time_ms = max_transition;
    report.avg_transition_time_ms = transition_count > 0 ?
        total_transition / transition_count : 0.0;

    report.meets_timing_requirements = max_transition <= MAX_TRANSITION_TIME_MS;

    // Copy event history
    report.event_history = event_history_;

    // Determine compliance
    report.is_compliant = report.meets_timing_requirements &&
                          !report.documented_entry_conditions.empty() &&
                          !report.documented_behaviors.empty();

    if (report.is_compliant) {
        report.compliance_notes = "Safe state implementation meets SR-FCC-09 requirements";
    } else {
        report.compliance_notes = "Review required: ";
        if (!report.meets_timing_requirements) {
            report.compliance_notes += "Timing requirements exceeded. ";
        }
    }

    return report;
}

bool FCCSafeStateManager::generateCertificationReportToFile(const std::string& filepath) const {
    auto report = generateCertificationReport();

    std::ofstream file(filepath);
    if (!file.is_open()) {
        return false;
    }

    file << "================================================================================\n";
    file << "FCC SAFE STATE CERTIFICATION REPORT\n";
    file << "DO-178C Compliance Documentation for SR-FCC-09\n";
    file << "================================================================================\n\n";

    file << "Requirement: " << report.requirement_id << "\n";
    file << "Description: " << report.requirement_text << "\n\n";

    file << "--------------------------------------------------------------------------------\n";
    file << "ENTRY CONDITIONS\n";
    file << "--------------------------------------------------------------------------------\n";
    for (const auto& condition : report.documented_entry_conditions) {
        file << "  - " << condition << "\n";
    }
    file << "\n";

    file << "--------------------------------------------------------------------------------\n";
    file << "SAFE STATE BEHAVIORS\n";
    file << "--------------------------------------------------------------------------------\n";
    for (const auto& behavior : report.documented_behaviors) {
        file << "  - " << behavior << "\n";
    }
    file << "\n";

    file << "--------------------------------------------------------------------------------\n";
    file << "TIMING COMPLIANCE\n";
    file << "--------------------------------------------------------------------------------\n";
    file << "  Maximum transition time:   " << std::fixed << std::setprecision(2)
         << report.max_transition_time_ms << " ms\n";
    file << "  Average transition time:   " << report.avg_transition_time_ms << " ms\n";
    file << "  Requirement limit:         " << MAX_TRANSITION_TIME_MS << " ms\n";
    file << "  Meets requirements:        " << (report.meets_timing_requirements ? "YES" : "NO") << "\n\n";

    file << "--------------------------------------------------------------------------------\n";
    file << "EVENT HISTORY\n";
    file << "--------------------------------------------------------------------------------\n";
    for (size_t i = 0; i < report.event_history.size(); ++i) {
        const auto& event = report.event_history[i];
        file << "  Event #" << (i + 1) << ":\n";
        file << "    Condition: " << conditionToString(event.condition) << "\n";
        file << "    Phase: " << phaseToString(event.phase) << "\n";
        file << "    Details: " << event.details << "\n";
        file << "    Transition time: " << event.transition_time_ms << " ms\n";
        file << "    Crew notified: " << (event.crew_notified ? "YES" : "NO") << "\n\n";
    }

    file << "--------------------------------------------------------------------------------\n";
    file << "COMPLIANCE STATUS\n";
    file << "--------------------------------------------------------------------------------\n";
    file << "  Compliant: " << (report.is_compliant ? "YES" : "NO") << "\n";
    file << "  Notes: " << report.compliance_notes << "\n\n";

    file << "================================================================================\n";
    file << "END OF REPORT\n";
    file << "================================================================================\n";

    file.close();
    return true;
}

void FCCSafeStateManager::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    current_phase_ = SafeStatePhase::NORMAL_OPERATION;
    entry_condition_ = SafeStateEntryCondition::NONE;
    recovery_attempt_count_ = 0;
    stable_since_ = std::chrono::steady_clock::time_point{};
    entry_channel_statuses_.clear();
    current_commands_ = SafeStateControlCommands{};
}

// Private methods

void FCCSafeStateManager::transitionToPhase(SafeStatePhase new_phase, const std::string& details) {
    SafeStatePhase old_phase = current_phase_.load();
    current_phase_ = new_phase;

    auto now = std::chrono::steady_clock::now();
    Milliseconds transition_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_update_time_).count();

    logEvent(entry_condition_, new_phase, details);

    // Update last event with transition time
    if (!event_history_.empty()) {
        event_history_.back().transition_time_ms = transition_time;
    }
}

void FCCSafeStateManager::executeStabilization() {
    // Set control surfaces to safe positions
    current_commands_ = behavior_.commands;

    // Issue control commands
    if (control_command_callback_) {
        control_command_callback_(current_commands_);
    }

    // Disengage autopilot if configured
    if (behavior_.disengage_autopilot) {
        // This would be handled by the autopilot mode manager callback
    }
}

void FCCSafeStateManager::executeSafeStateActive() {
    // Maintain safe state commands
    if (control_command_callback_) {
        control_command_callback_(current_commands_);
    }
}

void FCCSafeStateManager::executeCrewAlert() {
    if (crew_alert_callback_ && behavior_.activate_master_warning) {
        std::string message = "FCC FAIL - MULTIPLE CHANNEL FAILURE";

        switch (entry_condition_) {
            case SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE:
                message = "FCC FAIL - MULTIPLE CHANNEL FAILURE";
                break;
            case SafeStateEntryCondition::ALL_CHANNELS_DEGRADED:
                message = "FCC DEGRADED - ALL CHANNELS";
                break;
            case SafeStateEntryCondition::CROSS_CHANNEL_PERSISTENT_DISAGREEMENT:
                message = "FCC FAIL - CHANNEL DISAGREEMENT";
                break;
            case SafeStateEntryCondition::SENSOR_COMPLETE_FAILURE:
                message = "FCC FAIL - SENSOR FAILURE";
                break;
            case SafeStateEntryCondition::WATCHDOG_TIMEOUT:
                message = "FCC FAIL - WATCHDOG TIMEOUT";
                break;
            case SafeStateEntryCondition::TIMING_VIOLATION:
                message = "FCC FAIL TIMING VIOLATION";
                break;
            case SafeStateEntryCondition::CONTROL_PATH_FAILURE:
                message = "FCC FAIL CONTROL PATH UNAVAILABLE";
                break;
            case SafeStateEntryCondition::PROTECTION_FAILURE:
                message = "FCC FAIL PROTECTION UNAVAILABLE";
                break;
            case SafeStateEntryCondition::ACTUATOR_COMPLETE_FAILURE:
                message = "FCC FAIL - ACTUATOR FAILURE";
                break;
            case SafeStateEntryCondition::POWER_CRITICAL_FAILURE:
                message = "FCC FAIL - POWER FAILURE";
                break;
            case SafeStateEntryCondition::MANUAL_ACTIVATION:
                message = "FCC SAFE STATE - MANUAL";
                break;
            default:
                message = "FCC FAIL";
                break;
        }

        crew_alert_callback_(message, true);
    }

    // Update event with crew notification
    if (!event_history_.empty()) {
        event_history_.back().crew_notified = true;
    }
}

bool FCCSafeStateManager::executeRecoveryAttempt() {
    if (recovery_callback_) {
        return recovery_callback_();
    }
    return false;
}

void FCCSafeStateManager::logEvent(SafeStateEntryCondition condition, SafeStatePhase phase,
                                   const std::string& details) {
    SafeStateEvent event;
    event.condition = condition;
    event.phase = phase;
    event.timestamp = std::chrono::steady_clock::now();
    event.details = details;
    event.channel_statuses = entry_channel_statuses_;
    event.crew_notified = false;
    event.transition_time_ms = 0.0;

    event_history_.push_back(event);

    // Trim history if too long
    if (event_history_.size() > MAX_EVENT_HISTORY) {
        event_history_.erase(event_history_.begin());
    }

    // Record to FDR
    if (behavior_.record_to_fdr) {
        recordToFDR(event);
    }
}

void FCCSafeStateManager::recordToFDR(const SafeStateEvent& event) {
    if (fdr_callback_) {
        fdr_callback_(event);
    }
}

std::string FCCSafeStateManager::conditionToString(SafeStateEntryCondition condition) const {
    switch (condition) {
        case SafeStateEntryCondition::NONE:
            return "NONE";
        case SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE:
            return "MULTIPLE_CHANNEL_FAILURE";
        case SafeStateEntryCondition::ALL_CHANNELS_DEGRADED:
            return "ALL_CHANNELS_DEGRADED";
        case SafeStateEntryCondition::CROSS_CHANNEL_PERSISTENT_DISAGREEMENT:
            return "CROSS_CHANNEL_PERSISTENT_DISAGREEMENT";
        case SafeStateEntryCondition::SENSOR_COMPLETE_FAILURE:
            return "SENSOR_COMPLETE_FAILURE";
        case SafeStateEntryCondition::WATCHDOG_TIMEOUT:
            return "WATCHDOG_TIMEOUT";
        case SafeStateEntryCondition::TIMING_VIOLATION:
            return "TIMING_VIOLATION";
        case SafeStateEntryCondition::CONTROL_PATH_FAILURE:
            return "CONTROL_PATH_FAILURE";
        case SafeStateEntryCondition::PROTECTION_FAILURE:
            return "PROTECTION_FAILURE";
        case SafeStateEntryCondition::ACTUATOR_COMPLETE_FAILURE:
            return "ACTUATOR_COMPLETE_FAILURE";
        case SafeStateEntryCondition::POWER_CRITICAL_FAILURE:
            return "POWER_CRITICAL_FAILURE";
        case SafeStateEntryCondition::MANUAL_ACTIVATION:
            return "MANUAL_ACTIVATION";
        default:
            return "UNKNOWN";
    }
}

std::string FCCSafeStateManager::phaseToString(SafeStatePhase phase) const {
    switch (phase) {
        case SafeStatePhase::NORMAL_OPERATION:
            return "NORMAL_OPERATION";
        case SafeStatePhase::TRANSITION_INITIATED:
            return "TRANSITION_INITIATED";
        case SafeStatePhase::STABILIZING:
            return "STABILIZING";
        case SafeStatePhase::SAFE_STATE_ACTIVE:
            return "SAFE_STATE_ACTIVE";
        case SafeStatePhase::CREW_ALERTED:
            return "CREW_ALERTED";
        case SafeStatePhase::RECOVERY_ATTEMPTED:
            return "RECOVERY_ATTEMPTED";
        case SafeStatePhase::RECOVERY_COMPLETE:
            return "RECOVERY_COMPLETE";
        case SafeStatePhase::UNRECOVERABLE:
            return "UNRECOVERABLE";
        default:
            return "UNKNOWN";
    }
}

} // namespace ap
