/**
 * @file mode_annunciation_timing_validator.cpp
 * @brief Implementation of Mode Annunciation Timing Validator
 */

#include "mode_annunciation_timing_validator.h"
#include "annunciation_delivery.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <chrono>
#include <iostream>
#include <limits>

namespace ap {

ModeAnnunciationTimingValidator::ModeAnnunciationTimingValidator(const TimingValidationConfig& config)
    : config_(config),
      event_counter_(0),
      metrics_{},
      metrics_dirty_(true) {}

StatusCode ModeAnnunciationTimingValidator::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Clear any existing data
    pending_events_.clear();
    completed_events_.clear();
    metrics_ = ComprehensiveTimingMetrics{};
    metrics_dirty_ = true;

    // Initialize type compliance rates
    metrics_.type_compliance_rates[AnnunciationType::VISUAL_DISPLAY] = 0.0;
    metrics_.type_compliance_rates[AnnunciationType::AURAL_ALERT] = 0.0;
    metrics_.type_compliance_rates[AnnunciationType::STATUS_LIGHT] = 0.0;
    metrics_.type_compliance_rates[AnnunciationType::TEXT_MESSAGE] = 0.0;

    // Initialize priority compliance rates
    metrics_.priority_compliance_rates[AnnunciationPriority::CRITICAL] = 0.0;
    metrics_.priority_compliance_rates[AnnunciationPriority::WARNING] = 0.0;
    metrics_.priority_compliance_rates[AnnunciationPriority::CAUTION] = 0.0;
    metrics_.priority_compliance_rates[AnnunciationPriority::ADVISORY] = 0.0;
    metrics_.priority_compliance_rates[AnnunciationPriority::STATUS] = 0.0;

    if (config_.enable_real_time_monitoring) {
        std::cout << "ModeAnnunciationTimingValidator: Real-time monitoring enabled" << std::endl;
        std::cout << "DO-178C Section 2.2: Mode annunciations must update within 0.5 seconds" << std::endl;
    }

    return StatusCode::OK;
}

uint64_t ModeAnnunciationTimingValidator::recordAnnunciationRequest(
    AutopilotMode mode,
    AnnunciationType type,
    AnnunciationPriority priority,
    const std::string& display_id,
    TimePoint transition_time) {

    std::lock_guard<std::mutex> lock(mutex_);
    if (transition_time <= TimePoint{} || transition_time > std::chrono::steady_clock::now() ||
        event_counter_.load() == std::numeric_limits<uint64_t>::max()) {
        return 0U;
    }

    uint64_t event_id = ++event_counter_;

    AnnunciationTimingEvent event;
    event.mode = mode;
    event.type = type;
    event.priority = priority;
    event.request_time = transition_time;
    event.display_time = TimePoint{};
    event.display_identifier = display_id;
    event.event_id = event_id;
    event.elapsed_ms = 0.0;
    event.compliant = false;
    event.comprehensive_0_5s_compliant = false;

    pending_events_[event_id] = event;
    metrics_.total_events += 1.0;
    metrics_dirty_ = true;

    if (config_.enable_detailed_logging) {
        std::cout << "[TIMING] Annunciation request recorded - "
                  << "Event ID: " << event_id
                  << ", Mode: " << static_cast<int>(mode)
                  << ", Type: " << static_cast<int>(type)
                  << ", Priority: " << static_cast<int>(priority)
                  << ", Display: " << display_id << std::endl;
    }

    return event_id;
}

bool ModeAnnunciationTimingValidator::recordAnnunciationTimeout(
    uint64_t event_id, TimePoint observed_at) {
    std::vector<TimingViolationCallback> violation_callbacks;
    std::vector<TimingComplianceCallback> compliance_callbacks;
    std::unique_lock<std::mutex> lock(mutex_);
    auto it = pending_events_.find(event_id);
    if (it == pending_events_.end() || observed_at > std::chrono::steady_clock::now() ||
        observed_at <= it->second.request_time ||
        observed_at - it->second.request_time <= AnnunciationDelivery::deadline) {
        return false;
    }
    auto pending = pending_events_.extract(it);
    auto& event = pending.mapped();
    event.elapsed_ms = std::chrono::duration<double, std::milli>(
        observed_at - event.request_time).count();
    event.display_time = TimePoint{};
    event.compliant = false;
    event.comprehensive_0_5s_compliant = false;
    event.violation_reason = "No physical presentation confirmed within 500 ms";
    processCompletedEvent(event, violation_callbacks, compliance_callbacks);
    lock.unlock();
    invokeViolationCallbacks(event, violation_callbacks);
    return true;
}

bool ModeAnnunciationTimingValidator::recordAnnunciationDisplay(
    uint64_t event_id, TimePoint output_time) {
    std::vector<TimingViolationCallback> violation_callbacks;
    std::vector<TimingComplianceCallback> compliance_callbacks;
    std::unique_lock<std::mutex> lock(mutex_);

    auto it = pending_events_.find(event_id);
    if (it == pending_events_.end()) {
        std::cerr << "[TIMING] Warning: Unknown event ID " << event_id << std::endl;
        return false;
    }

    if (output_time < it->second.request_time || output_time > std::chrono::steady_clock::now()) {
        return false;
    }
    auto completed = pending_events_.extract(it);
    AnnunciationTimingEvent& event = completed.mapped();
    event.display_time = output_time;

    // Calculate elapsed time
    auto duration = event.display_time - event.request_time;
    event.elapsed_ms = std::chrono::duration<double, std::milli>(duration).count();

    // Check compliance
    double priority_limit = getPriorityTimingLimit(event.priority);
    event.compliant = (event.elapsed_ms <= priority_limit);
    event.comprehensive_0_5s_compliant = duration <= AnnunciationDelivery::deadline;

    // Check against strict DO-178C requirement
    if (!event.comprehensive_0_5s_compliant) {
        event.violation_reason = "Exceeded DO-178C 0.5s requirement (" +
                                formatDuration(event.elapsed_ms) + " > 500ms)";

        if (config_.enable_real_time_monitoring) {
            std::cerr << "[TIMING VIOLATION] " << event.violation_reason
                      << " - Mode: " << static_cast<int>(event.mode)
                      << ", Display: " << event.display_identifier << std::endl;
        }
    } else if (!event.compliant) {
        event.violation_reason = "Exceeded priority-specific limit (" +
                                formatDuration(event.elapsed_ms) + " > " +
                                formatDuration(priority_limit) + ")";
    }

    // Process completed event
    processCompletedEvent(event, violation_callbacks, compliance_callbacks);

    if (config_.enable_detailed_logging) {
        std::cout << "[TIMING] Annunciation displayed - "
                  << "Event ID: " << event_id
                  << ", Elapsed: " << formatDuration(event.elapsed_ms)
                  << ", Compliant: " << (event.comprehensive_0_5s_compliant ? "YES" : "NO") << std::endl;
    }

    const bool deadline_compliant = event.comprehensive_0_5s_compliant;
    lock.unlock();
    if (deadline_compliant) {
        invokeComplianceCallbacks(event, compliance_callbacks);
    } else {
        invokeViolationCallbacks(event, violation_callbacks);
    }

    return deadline_compliant;
}

bool ModeAnnunciationTimingValidator::validateTiming(uint64_t event_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    // Check in pending events first
    auto pending_it = pending_events_.find(event_id);
    if (pending_it != pending_events_.end()) {
        return false;
    }

    // Check in completed events
    for (const auto& event : completed_events_) {
        if (event.event_id == event_id) {
            return event.comprehensive_0_5s_compliant;
        }
    }

    return false;
}

ComprehensiveTimingMetrics ModeAnnunciationTimingValidator::getComprehensiveMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (metrics_dirty_) {
        const_cast<ModeAnnunciationTimingValidator*>(this)->calculateStatistics();
    }

    return metrics_;
}

std::string ModeAnnunciationTimingValidator::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (metrics_dirty_) {
        const_cast<ModeAnnunciationTimingValidator*>(this)->calculateStatistics();
    }

    std::ostringstream report;
    report << std::fixed << std::setprecision(2);

    report << "========================================\n";
    report << "MODE ANNUNCIATION TIMING CERTIFICATION REPORT\n";
    report << "DO-178C Section 2.2 Compliance Analysis\n";
    report << "========================================\n\n";

    // Executive Summary
    report << "EXECUTIVE SUMMARY\n";
    report << "-----------------\n";
    report << "Requirement: Mode annunciations must update within 0.5 seconds\n";
    report << "Overall Compliance: " << (metrics_.meets_do178c_requirements ? "PASS" : "FAIL") << "\n";
    report << "Comprehensive 0.5s Compliance: " << metrics_.comprehensive_0_5s_compliance_percentage << "%\n";
    report << "Total Events Analyzed: " << static_cast<int>(metrics_.total_events) << "\n\n";

    // Timing Statistics
    report << "TIMING STATISTICS\n";
    report << "-----------------\n";
    report << "Minimum Time: " << metrics_.min_timing_ms << " ms\n";
    report << "Maximum Time: " << metrics_.max_timing_ms << " ms\n";
    report << "Average Time: " << metrics_.avg_timing_ms << " ms\n";
    report << "Std Deviation: " << metrics_.std_deviation_ms << " ms\n";
    report << "95th Percentile: " << metrics_.percentile_95_ms << " ms\n";
    report << "99th Percentile: " << metrics_.percentile_99_ms << " ms\n\n";

    // Compliance by Type
    report << "COMPLIANCE BY ANNUNCIATION TYPE\n";
    report << "--------------------------------\n";
    for (const auto& [type, rate] : metrics_.type_compliance_rates) {
        std::string type_name;
        switch (type) {
            case AnnunciationType::VISUAL_DISPLAY: type_name = "Visual Display"; break;
            case AnnunciationType::AURAL_ALERT: type_name = "Aural Alert"; break;
            case AnnunciationType::STATUS_LIGHT: type_name = "Status Light"; break;
            case AnnunciationType::TEXT_MESSAGE: type_name = "Text Message"; break;
        }
        report << type_name << ": " << rate << "%";
        if (metrics_.type_avg_timing_ms.count(type) > 0) {
            report << " (Avg: " << metrics_.type_avg_timing_ms.at(type) << " ms)";
        }
        report << "\n";
    }
    report << "\n";

    // Compliance by Priority
    report << "COMPLIANCE BY PRIORITY LEVEL\n";
    report << "-----------------------------\n";
    for (const auto& [priority, rate] : metrics_.priority_compliance_rates) {
        std::string priority_name;
        double limit = getPriorityTimingLimit(priority);
        switch (priority) {
            case AnnunciationPriority::CRITICAL: priority_name = "Critical"; break;
            case AnnunciationPriority::WARNING: priority_name = "Warning"; break;
            case AnnunciationPriority::CAUTION: priority_name = "Caution"; break;
            case AnnunciationPriority::ADVISORY: priority_name = "Advisory"; break;
            case AnnunciationPriority::STATUS: priority_name = "Status"; break;
        }
        report << priority_name << " (" << limit << " ms limit): " << rate << "%";
        if (metrics_.priority_avg_timing_ms.count(priority) > 0) {
            report << " (Avg: " << metrics_.priority_avg_timing_ms.at(priority) << " ms)";
        }
        report << "\n";
    }
    report << "\n";

    // Display System Performance
    if (!metrics_.display_compliance_rates.empty()) {
        report << "DISPLAY SYSTEM PERFORMANCE\n";
        report << "--------------------------\n";
        for (const auto& [display, rate] : metrics_.display_compliance_rates) {
            report << display << ": " << rate << "%";
            if (metrics_.display_avg_timing_ms.count(display) > 0) {
                report << " (Avg: " << metrics_.display_avg_timing_ms.at(display) << " ms)";
            }
            report << "\n";
        }
        report << "\n";
    }

    // Worst Case Events
    if (!metrics_.worst_timing_events.empty()) {
        report << "WORST TIMING EVENTS (Top 5)\n";
        report << "----------------------------\n";
        size_t count = std::min(size_t(5), metrics_.worst_timing_events.size());
        for (size_t i = 0; i < count; ++i) {
            const auto& event = metrics_.worst_timing_events[i];
            report << i + 1 << ". Mode " << static_cast<int>(event.mode)
                   << ", " << event.elapsed_ms << " ms"
                   << " (" << event.display_identifier << ")\n";
        }
        report << "\n";
    }

    // Certification Issues
    if (!metrics_.certification_issues.empty()) {
        report << "CERTIFICATION ISSUES\n";
        report << "--------------------\n";
        for (const auto& issue : metrics_.certification_issues) {
            report << "- " << issue << "\n";
        }
        report << "\n";
    }

    // Recommendations
    report << "RECOMMENDATIONS\n";
    report << "----------------\n";
    if (metrics_.meets_do178c_requirements) {
        report << "- System meets DO-178C Section 2.2 timing requirements\n";
        report << "- Continue monitoring to maintain compliance\n";
    } else {
        report << "- CRITICAL: System does not meet DO-178C timing requirements\n";
        report << "- Investigate and optimize slow annunciation paths\n";
        report << "- Focus on displays/systems with lowest compliance rates\n";
        if (metrics_.max_timing_ms > DO178C_0_5S_LIMIT_MS) {
            report << "- Maximum timing (" << metrics_.max_timing_ms
                   << " ms) exceeds 500ms limit\n";
        }
    }

    // Timestamp
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    report << "\nReport generated: " << std::ctime(&time_t);
    report << "========================================\n";

    return report.str();
}

bool ModeAnnunciationTimingValidator::meetsDoRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (metrics_dirty_) {
        const_cast<ModeAnnunciationTimingValidator*>(this)->calculateStatistics();
    }

    return metrics_.meets_do178c_requirements;
}

std::vector<AnnunciationTimingEvent> ModeAnnunciationTimingValidator::getRecentViolations(size_t count) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<AnnunciationTimingEvent> violations;

    // Collect all violations
    for (const auto& event : completed_events_) {
        if (!event.comprehensive_0_5s_compliant) {
            violations.push_back(event);
        }
    }

    // Sort by time (most recent first)
    std::sort(violations.begin(), violations.end(),
              [](const AnnunciationTimingEvent& a, const AnnunciationTimingEvent& b) {
                  return a.display_time > b.display_time;
              });

    // Return requested count
    if (count > 0 && violations.size() > count) {
        violations.resize(count);
    }

    return violations;
}

void ModeAnnunciationTimingValidator::registerViolationCallback(TimingViolationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callbacks_.push_back(callback);
}

void ModeAnnunciationTimingValidator::registerComplianceCallback(TimingComplianceCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    compliance_callbacks_.push_back(callback);
}

StatusCode ModeAnnunciationTimingValidator::clearHistory() {
    std::lock_guard<std::mutex> lock(mutex_);

    pending_events_.clear();
    completed_events_.clear();
    metrics_ = ComprehensiveTimingMetrics{};
    metrics_dirty_ = true;

    return StatusCode::OK;
}

StatusCode ModeAnnunciationTimingValidator::exportTimingData(const std::string& filename) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ofstream file(filename);
    if (!file.is_open()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    // Write CSV header
    file << "EventID,Mode,Type,Priority,Display,RequestTime,DisplayTime,ElapsedMs,"
         << "Compliant,Comprehensive0_5sCompliant,ViolationReason\n";

    // Write event data
    for (const auto& event : completed_events_) {
        file << event.event_id << ","
             << static_cast<int>(event.mode) << ","
             << static_cast<int>(event.type) << ","
             << static_cast<int>(event.priority) << ","
             << event.display_identifier << ","
             << std::chrono::duration<double>(event.request_time.time_since_epoch()).count() << ","
             << std::chrono::duration<double>(event.display_time.time_since_epoch()).count() << ","
             << event.elapsed_ms << ","
             << (event.compliant ? "true" : "false") << ","
             << (event.comprehensive_0_5s_compliant ? "true" : "false") << ","
             << "\"" << event.violation_reason << "\"\n";
    }

    file.close();
    return StatusCode::OK;
}

bool ModeAnnunciationTimingValidator::getTimingEvent(uint64_t event_id, AnnunciationTimingEvent& event) const {
    std::lock_guard<std::mutex> lock(mutex_);

    // Check pending events
    auto pending_it = pending_events_.find(event_id);
    if (pending_it != pending_events_.end()) {
        event = pending_it->second;
        return true;
    }

    // Check completed events
    for (const auto& completed_event : completed_events_) {
        if (completed_event.event_id == event_id) {
            event = completed_event;
            return true;
        }
    }

    return false;
}

std::string ModeAnnunciationTimingValidator::performTrendAnalysis() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream analysis;
    analysis << std::fixed << std::setprecision(2);

    analysis << "TIMING TREND ANALYSIS\n";
    analysis << "=====================\n\n";

    if (completed_events_.size() < 10) {
        analysis << "Insufficient data for trend analysis (minimum 10 events required)\n";
        return analysis.str();
    }

    // Analyze compliance trend over time
    const size_t window_size = 100;
    std::vector<double> compliance_window;

    for (size_t i = 0; i < completed_events_.size(); ++i) {
        compliance_window.push_back(completed_events_[i].comprehensive_0_5s_compliant ? 1.0 : 0.0);

        if (compliance_window.size() > window_size) {
            compliance_window.erase(compliance_window.begin());
        }

        if (compliance_window.size() >= 10 && i % 10 == 0) {
            double window_compliance = std::accumulate(compliance_window.begin(),
                                                     compliance_window.end(), 0.0) /
                                                     compliance_window.size() * 100.0;
            analysis << "Events " << (i - compliance_window.size() + 1) << "-" << i
                    << ": " << window_compliance << "% compliance\n";
        }
    }

    // Analyze by time of day patterns
    std::map<int, std::pair<double, size_t>> hourly_stats;
    for (const auto& event : completed_events_) {
        auto steady_duration = event.display_time - std::chrono::steady_clock::now();
        auto system_duration = std::chrono::duration_cast<std::chrono::system_clock::duration>(steady_duration);
        auto time_t = std::chrono::system_clock::to_time_t(
            std::chrono::system_clock::now() + system_duration);
        struct tm* tm_info = localtime(&time_t);
        int hour = tm_info->tm_hour;

        if (hourly_stats.find(hour) == hourly_stats.end()) {
            hourly_stats[hour] = {0.0, 0};
        }
        hourly_stats[hour].first += event.elapsed_ms;
        hourly_stats[hour].second++;
    }

    analysis << "\nAverage Timing by Hour:\n";
    for (const auto& [hour, stats] : hourly_stats) {
        double avg = stats.first / stats.second;
        analysis << "Hour " << std::setw(2) << hour << ": "
                << avg << " ms (n=" << stats.second << ")\n";
    }

    // Identify patterns
    analysis << "\nKey Findings:\n";

    // Check if performance is degrading over time
    if (completed_events_.size() >= 20) {
        size_t recent_violations = 0;
        size_t older_violations = 0;
        size_t half_point = completed_events_.size() / 2;

        for (size_t i = 0; i < half_point; ++i) {
            if (!completed_events_[i].comprehensive_0_5s_compliant) older_violations++;
        }
        for (size_t i = half_point; i < completed_events_.size(); ++i) {
            if (!completed_events_[i].comprehensive_0_5s_compliant) recent_violations++;
        }

        if (recent_violations > older_violations * 1.5) {
            analysis << "- WARNING: Performance degradation detected\n";
        } else if (recent_violations < older_violations * 0.5) {
            analysis << "- Positive trend: Performance improving\n";
        } else {
            analysis << "- Performance remains stable\n";
        }
    }

    return analysis.str();
}

TimingValidationConfig ModeAnnunciationTimingValidator::getConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_;
}

StatusCode ModeAnnunciationTimingValidator::updateConfiguration(const TimingValidationConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
    return StatusCode::OK;
}

void ModeAnnunciationTimingValidator::processCompletedEvent(
    AnnunciationTimingEvent& event,
    std::vector<TimingViolationCallback>& violation_callbacks,
    std::vector<TimingComplianceCallback>& compliance_callbacks) {
    // Add to completed events
    completed_events_.push_back(event);

    // Maintain history size limit
    while (completed_events_.size() > config_.event_history_size) {
        completed_events_.pop_front();
    }

    // Update metrics
    updateMetrics(event);

    // Log event if enabled
    if (config_.enable_detailed_logging) {
        logTimingEvent(event);
    }

    if (config_.enable_callbacks) {
        if (event.comprehensive_0_5s_compliant) {
            compliance_callbacks = compliance_callbacks_;
        } else {
            violation_callbacks = violation_callbacks_;
        }
    }
}

void ModeAnnunciationTimingValidator::updateMetrics(const AnnunciationTimingEvent& event) {
    metrics_dirty_ = true;

    if (event.comprehensive_0_5s_compliant) {
        metrics_.compliant_events++;
    } else {
        metrics_.violation_events++;
    }

    // Update type-specific counters
    if (metrics_.type_violation_counts.find(event.type) == metrics_.type_violation_counts.end()) {
        metrics_.type_violation_counts[event.type] = 0;
    }
    if (!event.comprehensive_0_5s_compliant) {
        metrics_.type_violation_counts[event.type]++;
    }

    // Update priority-specific counters
    if (metrics_.priority_violation_counts.find(event.priority) == metrics_.priority_violation_counts.end()) {
        metrics_.priority_violation_counts[event.priority] = 0;
    }
    if (!event.comprehensive_0_5s_compliant) {
        metrics_.priority_violation_counts[event.priority]++;
    }
}

void ModeAnnunciationTimingValidator::calculateStatistics() {
    metrics_.compliance_percentage = metrics_.total_events > 0.0
        ? (metrics_.compliant_events / metrics_.total_events) * 100.0
        : 0.0;
    metrics_.comprehensive_0_5s_compliance_percentage = metrics_.compliance_percentage;

    if (completed_events_.empty()) {
        metrics_.min_timing_ms = 0.0;
        metrics_.max_timing_ms = 0.0;
        metrics_.avg_timing_ms = 0.0;
        metrics_.std_deviation_ms = 0.0;
        metrics_.percentile_95_ms = 0.0;
        metrics_.percentile_99_ms = 0.0;
        metrics_.certification_issues.clear();
        metrics_.meets_do178c_requirements = false;
        if (metrics_.total_events == 0.0) {
            metrics_.certification_issues.push_back("No presentation measurements are available");
        } else if (!pending_events_.empty()) {
            metrics_.certification_issues.push_back(
                "Pending annunciations have no confirmed presentation");
        }
        metrics_dirty_ = false;
        return;
    }

    // Extract timing values
    std::vector<double> timings;
    for (const auto& event : completed_events_) {
        timings.push_back(event.elapsed_ms);
    }

    // Sort for percentiles
    std::vector<double> sorted_timings = timings;
    std::sort(sorted_timings.begin(), sorted_timings.end());

    // Basic statistics
    metrics_.min_timing_ms = sorted_timings.front();
    metrics_.max_timing_ms = sorted_timings.back();

    double sum = std::accumulate(timings.begin(), timings.end(), 0.0);
    metrics_.avg_timing_ms = sum / timings.size();

    // Standard deviation
    double sq_sum = 0.0;
    for (double timing : timings) {
        sq_sum += (timing - metrics_.avg_timing_ms) * (timing - metrics_.avg_timing_ms);
    }
    metrics_.std_deviation_ms = std::sqrt(sq_sum / timings.size());

    // Percentiles
    metrics_.percentile_95_ms = calculatePercentile(sorted_timings, 95.0);
    metrics_.percentile_99_ms = calculatePercentile(sorted_timings, 99.0);

    // Type-specific compliance rates
    std::map<AnnunciationType, std::pair<double, size_t>> type_stats;
    for (const auto& event : completed_events_) {
        if (type_stats.find(event.type) == type_stats.end()) {
            type_stats[event.type] = {0.0, 0};
        }
        type_stats[event.type].first += event.elapsed_ms;
        type_stats[event.type].second++;

        auto& rate = metrics_.type_compliance_rates[event.type];
        if (event.comprehensive_0_5s_compliant) {
            rate = ((rate * (type_stats[event.type].second - 1)) + 100.0) / type_stats[event.type].second;
        } else {
            rate = (rate * (type_stats[event.type].second - 1)) / type_stats[event.type].second;
        }
    }

    // Calculate type averages
    for (const auto& [type, stats] : type_stats) {
        metrics_.type_avg_timing_ms[type] = stats.first / stats.second;
    }

    // Priority-specific compliance rates
    std::map<AnnunciationPriority, std::pair<double, size_t>> priority_stats;
    for (const auto& event : completed_events_) {
        if (priority_stats.find(event.priority) == priority_stats.end()) {
            priority_stats[event.priority] = {0.0, 0};
        }
        priority_stats[event.priority].first += event.elapsed_ms;
        priority_stats[event.priority].second++;

        auto& rate = metrics_.priority_compliance_rates[event.priority];
        if (event.comprehensive_0_5s_compliant) {
            rate = ((rate * (priority_stats[event.priority].second - 1)) + 100.0) /
                   priority_stats[event.priority].second;
        } else {
            rate = (rate * (priority_stats[event.priority].second - 1)) /
                   priority_stats[event.priority].second;
        }
    }

    // Calculate priority averages
    for (const auto& [priority, stats] : priority_stats) {
        metrics_.priority_avg_timing_ms[priority] = stats.first / stats.second;
    }

    // Display-specific statistics
    std::map<std::string, std::pair<double, size_t>> display_stats;
    for (const auto& event : completed_events_) {
        if (display_stats.find(event.display_identifier) == display_stats.end()) {
            display_stats[event.display_identifier] = {0.0, 0};
        }
        display_stats[event.display_identifier].first += event.elapsed_ms;
        display_stats[event.display_identifier].second++;

        auto& rate = metrics_.display_compliance_rates[event.display_identifier];
        if (event.comprehensive_0_5s_compliant) {
            rate = ((rate * (display_stats[event.display_identifier].second - 1)) + 100.0) /
                   display_stats[event.display_identifier].second;
        } else {
            rate = (rate * (display_stats[event.display_identifier].second - 1)) /
                   display_stats[event.display_identifier].second;
        }
    }

    // Calculate display averages
    for (const auto& [display, stats] : display_stats) {
        metrics_.display_avg_timing_ms[display] = stats.first / stats.second;
    }

    // Find worst timing events
    metrics_.worst_timing_events.clear();
    std::vector<AnnunciationTimingEvent> all_events(completed_events_.begin(), completed_events_.end());
    std::sort(all_events.begin(), all_events.end(),
              [](const AnnunciationTimingEvent& a, const AnnunciationTimingEvent& b) {
                  return a.elapsed_ms > b.elapsed_ms;
              });

    size_t worst_count = std::min(size_t(10), all_events.size());
    for (size_t i = 0; i < worst_count; ++i) {
        metrics_.worst_timing_events.push_back(all_events[i]);
    }

    // Certification assessment
    metrics_.certification_issues.clear();
    metrics_.meets_do178c_requirements =
        metrics_.violation_events == 0.0 && pending_events_.empty();

    if (metrics_.violation_events > 0.0) {
        metrics_.certification_issues.push_back(
            "One or more annunciations missed the 500ms deadline");
    }

    if (!pending_events_.empty()) {
        metrics_.certification_issues.push_back(
            "Pending annunciations have no confirmed presentation");
    }

    if (metrics_.max_timing_ms > DO178C_0_5S_LIMIT_MS) {
        metrics_.meets_do178c_requirements = false;
        metrics_.certification_issues.push_back(
            "Maximum timing exceeds 500ms DO-178C requirement");
    }

    if (metrics_.percentile_99_ms > DO178C_0_5S_LIMIT_MS) {
        metrics_.meets_do178c_requirements = false;
        metrics_.certification_issues.push_back(
            "99th percentile timing exceeds 500ms requirement");
    }

    metrics_dirty_ = false;
}

double ModeAnnunciationTimingValidator::getPriorityTimingLimit(AnnunciationPriority priority) const {
    switch (priority) {
        case AnnunciationPriority::CRITICAL:
            return CRITICAL_TIMING_LIMIT_MS;
        case AnnunciationPriority::WARNING:
            return WARNING_TIMING_LIMIT_MS;
        case AnnunciationPriority::CAUTION:
            return CAUTION_TIMING_LIMIT_MS;
        case AnnunciationPriority::ADVISORY:
            return ADVISORY_TIMING_LIMIT_MS;
        case AnnunciationPriority::STATUS:
        default:
            return STATUS_TIMING_LIMIT_MS;
    }
}

void ModeAnnunciationTimingValidator::invokeViolationCallbacks(
    const AnnunciationTimingEvent& event,
    const std::vector<TimingViolationCallback>& callbacks) {
    for (const auto& callback : callbacks) {
        try {
            callback(event);
        } catch (...) {
            std::cerr << "[TIMING] Exception in violation callback\n";
        }
    }
}

void ModeAnnunciationTimingValidator::invokeComplianceCallbacks(
    const AnnunciationTimingEvent& event,
    const std::vector<TimingComplianceCallback>& callbacks) {
    for (const auto& callback : callbacks) {
        try {
            callback(event);
        } catch (...) {
            std::cerr << "[TIMING] Exception in compliance callback\n";
        }
    }
}

void ModeAnnunciationTimingValidator::logTimingEvent(const AnnunciationTimingEvent& event) const {
    std::cout << "[TIMING EVENT] "
              << "Mode: " << static_cast<int>(event.mode)
              << ", Type: " << static_cast<int>(event.type)
              << ", Priority: " << static_cast<int>(event.priority)
              << ", Display: " << event.display_identifier
              << ", Elapsed: " << formatDuration(event.elapsed_ms)
              << ", Compliant: " << (event.comprehensive_0_5s_compliant ? "YES" : "NO");

    if (!event.violation_reason.empty()) {
        std::cout << ", Reason: " << event.violation_reason;
    }

    std::cout << std::endl;
}

std::string ModeAnnunciationTimingValidator::formatDuration(double ms) const {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(1) << ms << "ms";
    return oss.str();
}

double ModeAnnunciationTimingValidator::calculatePercentile(const std::vector<double>& sorted_values,
                                                           double percentile) const {
    if (sorted_values.empty()) return 0.0;

    size_t n = sorted_values.size();
    double rank = (percentile / 100.0) * (n - 1);
    size_t lower_index = static_cast<size_t>(std::floor(rank));
    size_t upper_index = static_cast<size_t>(std::ceil(rank));

    if (lower_index == upper_index) {
        return sorted_values[lower_index];
    }

    double lower_value = sorted_values[lower_index];
    double upper_value = sorted_values[upper_index];
    double fraction = rank - lower_index;

    return lower_value + fraction * (upper_value - lower_value);
}

} // namespace ap
