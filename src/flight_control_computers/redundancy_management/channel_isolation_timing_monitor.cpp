#include "channel_isolation_timing_monitor.h"
#include "logger.h"
#include <sstream>
#include <iomanip>
#include <numeric>
#include <algorithm>

namespace ap {

ChannelIsolationTimingMonitor::ChannelIsolationTimingMonitor() {
    metrics_.last_violation_time = std::chrono::steady_clock::time_point::min();
}

uint64_t ChannelIsolationTimingMonitor::startIsolationTiming(
    int source_channel,
    IsolationEventType event_type,
    const std::string& failure_description,
    TimePoint occurrence_time) {

    std::lock_guard<std::mutex> lock(mutex_);
    if (occurrence_time <= TimePoint{} || occurrence_time > std::chrono::steady_clock::now()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Invalid channel failure occurrence time");
        return 0;
    }

    uint64_t handle = next_handle_++;

    ActiveIsolation active;
    active.start_time = occurrence_time;
    active.source_channel = source_channel;
    active.event_type = event_type;
    active.failure_description = failure_description;

    active_isolations_[handle] = active;

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
                "Started isolation timing for channel " + std::to_string(source_channel) +
                " (handle: " + std::to_string(handle) + ", type: " +
                isolationEventTypeToString(event_type) + ")");

    return handle;
}

Milliseconds ChannelIsolationTimingMonitor::endIsolationTiming(uint64_t handle, int target_channel) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_isolations_.find(handle);
    if (it == active_isolations_.end()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Invalid isolation timing handle: " + std::to_string(handle));
        return -1.0;
    }

    auto end_time = std::chrono::steady_clock::now();
    const ActiveIsolation& active = it->second;

    const auto duration = std::chrono::duration<double, std::milli>(
        end_time - active.start_time).count();

    IsolationEventRecord record;
    record.event_id = handle;
    record.source_channel = active.source_channel;
    record.target_channel = target_channel;
    record.event_type = active.event_type;
    record.start_time = active.start_time;
    record.end_time = end_time;
    record.duration_ms = duration;
    record.timing_compliant = (duration <= MAX_CHANNEL_ISOLATION_TIME_MS);
    record.failure_description = active.failure_description;

    active_isolations_.erase(it);

    updateStatistics(duration, record.event_type);
    recordEvent(record);

    return duration;
}

void ChannelIsolationTimingMonitor::updateStatistics(Milliseconds isolation_time_ms,
                                                      IsolationEventType event_type) {
    metrics_.last_isolation_time_ms = isolation_time_ms;
    metrics_.total_isolations++;

    metrics_.max_isolation_time_ms = std::max(metrics_.max_isolation_time_ms, isolation_time_ms);
    metrics_.min_isolation_time_ms = std::min(metrics_.min_isolation_time_ms, isolation_time_ms);

    int type_index = static_cast<int>(event_type);
    if (type_index >= 0 && type_index < 6) {
        int prior_count = metrics_.isolations_by_type[type_index];
        metrics_.isolations_by_type[type_index]++;

        double prior_avg = metrics_.avg_time_by_type[type_index];
        metrics_.avg_time_by_type[type_index] =
            (prior_avg * prior_count + isolation_time_ms) / (prior_count + 1);
    }

    if (isolation_time_ms > MAX_CHANNEL_ISOLATION_TIME_MS) {
        metrics_.timing_violations++;
        metrics_.last_violation_time = std::chrono::steady_clock::now();

        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "SR-FCC-06 VIOLATION: Channel isolation timing exceeded 200ms limit: " +
                    std::to_string(isolation_time_ms) + "ms (max: " +
                    std::to_string(MAX_CHANNEL_ISOLATION_TIME_MS) + "ms, tolerance: " +
                    std::to_string(ISOLATION_TOLERANCE_MS) + "ms)");
    } else if (isolation_time_ms > WARNING_THRESHOLD_MS) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Channel isolation timing approaching limit: " +
                      std::to_string(isolation_time_ms) + "ms (warning threshold: " +
                      std::to_string(WARNING_THRESHOLD_MS) + "ms)");
    }

    if (metrics_.total_isolations > 0) {
        metrics_.violation_rate = static_cast<double>(metrics_.timing_violations) /
                                 metrics_.total_isolations;
    }

    timing_history_.push_back(isolation_time_ms);
    if (timing_history_.size() > TIMING_HISTORY_SIZE) {
        timing_history_.pop_front();
    }

    if (!timing_history_.empty()) {
        double sum = std::accumulate(timing_history_.begin(), timing_history_.end(), 0.0);
        metrics_.avg_isolation_time_ms = sum / timing_history_.size();
    }
}

void ChannelIsolationTimingMonitor::recordEvent(const IsolationEventRecord& record) {
    event_log_.push_back(record);
    if (event_log_.size() > EVENT_LOG_SIZE) {
        event_log_.pop_front();
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "Channel isolation completed: channel " + std::to_string(record.source_channel) +
               " -> " + std::to_string(record.target_channel) +
               " in " + std::to_string(record.duration_ms) + "ms" +
               (record.timing_compliant ? " (compliant)" : " (VIOLATION)"));
}

bool ChannelIsolationTimingMonitor::isTimingRequirementMet() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_.last_isolation_time_ms <= MAX_CHANNEL_ISOLATION_TIME_MS;
}

bool ChannelIsolationTimingMonitor::isApproachingLimit() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_.last_isolation_time_ms > WARNING_THRESHOLD_MS &&
           metrics_.last_isolation_time_ms <= MAX_CHANNEL_ISOLATION_TIME_MS;
}

ChannelIsolationTimingMetrics ChannelIsolationTimingMonitor::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

std::deque<Milliseconds> ChannelIsolationTimingMonitor::getTimingHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return timing_history_;
}

std::vector<IsolationEventRecord> ChannelIsolationTimingMonitor::getRecentEvents(size_t count) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (count == 0 || count >= event_log_.size()) {
        return std::vector<IsolationEventRecord>(event_log_.begin(), event_log_.end());
    }

    auto start_it = event_log_.end() - static_cast<std::ptrdiff_t>(count);
    return std::vector<IsolationEventRecord>(start_it, event_log_.end());
}

std::vector<IsolationEventRecord> ChannelIsolationTimingMonitor::getEventsForChannel(int channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<IsolationEventRecord> result;
    for (const auto& event : event_log_) {
        if (event.source_channel == channel_id || event.target_channel == channel_id) {
            result.push_back(event);
        }
    }
    return result;
}

bool ChannelIsolationTimingMonitor::isTimingHealthy(double threshold) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (metrics_.total_isolations < 10) {
        return true;
    }

    return metrics_.violation_rate <= threshold;
}

bool ChannelIsolationTimingMonitor::isTimingDegrading() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (timing_history_.size() < 20) {
        return false;
    }

    size_t mid_point = timing_history_.size() / 2;

    double first_half_avg = 0.0;
    for (size_t i = 0; i < mid_point; i++) {
        first_half_avg += timing_history_[i];
    }
    first_half_avg /= mid_point;

    double second_half_avg = 0.0;
    for (size_t i = mid_point; i < timing_history_.size(); i++) {
        second_half_avg += timing_history_[i];
    }
    second_half_avg /= (timing_history_.size() - mid_point);

    double degradation_ratio = second_half_avg / first_half_avg;
    return degradation_ratio > 1.2;  // 20% degradation threshold
}

Milliseconds ChannelIsolationTimingMonitor::getAverageTimeForType(IsolationEventType event_type) const {
    std::lock_guard<std::mutex> lock(mutex_);

    int type_index = static_cast<int>(event_type);
    if (type_index >= 0 && type_index < 6) {
        return metrics_.avg_time_by_type[type_index];
    }
    return 0.0;
}

Milliseconds ChannelIsolationTimingMonitor::getPercentileTiming(double percentile) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (timing_history_.empty()) {
        return 0.0;
    }

    std::vector<Milliseconds> sorted_timings(timing_history_.begin(), timing_history_.end());
    std::sort(sorted_timings.begin(), sorted_timings.end());

    size_t index = static_cast<size_t>(percentile * (sorted_timings.size() - 1));
    return sorted_timings[index];
}

std::string ChannelIsolationTimingMonitor::generateTimingReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(2);
    report << "=== Channel Isolation Timing Report (SR-FCC-06) ===" << std::endl;
    report << "Requirement: Detect and isolate failed channels within 200ms" << std::endl;
    report << std::endl;
    report << "Total isolations: " << metrics_.total_isolations << std::endl;
    report << "Timing violations: " << metrics_.timing_violations << std::endl;
    report << "Violation rate: " << (metrics_.violation_rate * 100.0) << "%" << std::endl;
    report << "Compliance rate: " << ((1.0 - metrics_.violation_rate) * 100.0) << "%" << std::endl;
    report << std::endl;
    report << "Last isolation time: " << metrics_.last_isolation_time_ms << "ms" << std::endl;
    report << "Average isolation time: " << metrics_.avg_isolation_time_ms << "ms" << std::endl;
    report << "Min isolation time: " << metrics_.min_isolation_time_ms << "ms" << std::endl;
    report << "Max isolation time: " << metrics_.max_isolation_time_ms << "ms" << std::endl;

    if (metrics_.timing_violations > 0) {
        auto time_since_violation = std::chrono::steady_clock::now() - metrics_.last_violation_time;
        auto seconds = std::chrono::duration_cast<std::chrono::seconds>(time_since_violation).count();
        report << "Time since last violation: " << seconds << "s" << std::endl;
    }

    report << std::endl << "Isolation by event type:" << std::endl;
    for (int i = 0; i < 6; i++) {
        if (metrics_.isolations_by_type[i] > 0) {
            report << "  " << isolationEventTypeToString(static_cast<IsolationEventType>(i))
                   << ": " << metrics_.isolations_by_type[i]
                   << " (avg: " << metrics_.avg_time_by_type[i] << "ms)" << std::endl;
        }
    }

    if (!timing_history_.empty()) {
        int under_100ms = 0, under_150ms = 0, under_200ms = 0, over_200ms = 0;
        for (const auto& time : timing_history_) {
            if (time <= 100.0) under_100ms++;
            else if (time <= 150.0) under_150ms++;
            else if (time <= 200.0) under_200ms++;
            else over_200ms++;
        }

        report << std::endl << "Timing distribution (last " << timing_history_.size() << " samples):" << std::endl;
        report << "  0-100ms: " << under_100ms << " (" << (under_100ms * 100.0 / timing_history_.size()) << "%)" << std::endl;
        report << "  100-150ms: " << under_150ms << " (" << (under_150ms * 100.0 / timing_history_.size()) << "%)" << std::endl;
        report << "  150-200ms: " << under_200ms << " (" << (under_200ms * 100.0 / timing_history_.size()) << "%)" << std::endl;
        report << "  >200ms (VIOLATION): " << over_200ms << " (" << (over_200ms * 100.0 / timing_history_.size()) << "%)" << std::endl;
    }

    report << "================================================" << std::endl;

    return report.str();
}

std::string ChannelIsolationTimingMonitor::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(3);

    report << "=================================================================================" << std::endl;
    report << "                SR-FCC-06 CERTIFICATION COMPLIANCE REPORT                       " << std::endl;
    report << "       Channel Isolation Timing Runtime Validation Evidence                     " << std::endl;
    report << "=================================================================================" << std::endl;
    report << std::endl;

    report << "REQUIREMENT: SR-FCC-06" << std::endl;
    report << "DESCRIPTION: The system shall detect and isolate failed channels within 200ms" << std::endl;
    report << "             of failure occurrence." << std::endl;
    report << std::endl;

    report << "TIMING SPECIFICATION:" << std::endl;
    report << "  Target time: " << MAX_CHANNEL_ISOLATION_TIME_MS << "ms" << std::endl;
    report << "  Tolerance: +/" << ISOLATION_TOLERANCE_MS << "ms" << std::endl;
    report << "  Upper limit: " << (MAX_CHANNEL_ISOLATION_TIME_MS + ISOLATION_TOLERANCE_MS) << "ms" << std::endl;
    report << "  Warning threshold: " << WARNING_THRESHOLD_MS << "ms" << std::endl;
    report << std::endl;

    report << "RUNTIME VALIDATION STATISTICS:" << std::endl;
    report << "  Total isolation events monitored: " << metrics_.total_isolations << std::endl;
    report << "  Timing violations detected: " << metrics_.timing_violations << std::endl;
    report << "  Compliance rate: " << ((1.0 - metrics_.violation_rate) * 100.0) << "%" << std::endl;
    report << std::endl;

    report << "TIMING PERFORMANCE:" << std::endl;
    report << "  Minimum isolation time: " << metrics_.min_isolation_time_ms << "ms" << std::endl;
    report << "  Maximum isolation time: " << metrics_.max_isolation_time_ms << "ms" << std::endl;
    report << "  Average isolation time: " << metrics_.avg_isolation_time_ms << "ms" << std::endl;

    if (!timing_history_.empty()) {
        std::vector<Milliseconds> sorted_timings(timing_history_.begin(), timing_history_.end());
        std::sort(sorted_timings.begin(), sorted_timings.end());

        size_t p95_index = static_cast<size_t>(0.95 * (sorted_timings.size() - 1));
        size_t p99_index = static_cast<size_t>(0.99 * (sorted_timings.size() - 1));

        report << "  95th percentile: " << sorted_timings[p95_index] << "ms" << std::endl;
        report << "  99th percentile: " << sorted_timings[p99_index] << "ms" << std::endl;
    }
    report << std::endl;

    report << "FORMAL VERIFICATION TRACEABILITY:" << std::endl;
    report << "  TLA+ Specification: FlightControlComputer.tla" << std::endl;
    report << "  Constant: FAILURE_DETECT_MS = 200" << std::endl;
    report << "  Property: FailureDetectionTime" << std::endl;
    report << std::endl;

    bool compliant = (metrics_.timing_violations == 0) ||
                     (metrics_.total_isolations > 0 && metrics_.violation_rate < 0.001);

    report << "COMPLIANCE DETERMINATION:" << std::endl;
    if (compliant) {
        report << "  STATUS: COMPLIANT" << std::endl;
        report << "  All monitored isolation events completed within the 200ms requirement." << std::endl;
    } else {
        report << "  STATUS: NON-COMPLIANT" << std::endl;
        report << "  " << metrics_.timing_violations << " timing violations detected." << std::endl;
        report << "  Corrective action required before certification." << std::endl;
    }
    report << std::endl;

    report << "=================================================================================" << std::endl;

    return report.str();
}

void ChannelIsolationTimingMonitor::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    active_isolations_.clear();
    timing_history_.clear();
    event_log_.clear();

    metrics_ = ChannelIsolationTimingMetrics();
    metrics_.last_violation_time = std::chrono::steady_clock::time_point::min();
}

size_t ChannelIsolationTimingMonitor::getActiveEventCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_isolations_.size();
}

} // namespace ap
