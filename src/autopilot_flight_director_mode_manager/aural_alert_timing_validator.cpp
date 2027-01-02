#include "aural_alert_timing_validator.h"
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <iostream>
#include <cmath>

namespace ap {

AuralAlertTimingValidator::AuralAlertTimingValidator()
    : initialized_(false),
      detailed_logging_(false) {

    // Initialize metrics
    metrics_.total_alerts_validated = 0;
    metrics_.timing_compliant_count = 0;
    metrics_.do178c_compliant_count = 0;
    metrics_.average_latency_ms = 0.0;
    metrics_.max_latency_ms = 0.0;
    metrics_.min_latency_ms = 0.0;
    metrics_.do178c_compliance_percentage = 100.0;
    metrics_.critical_violations = 0;
    metrics_.warning_violations = 0;
    metrics_.comprehensive_500ms_violations = 0;
}

AuralAlertTimingValidator::~AuralAlertTimingValidator() {
    if (aural_alert_system_ && alert_callback_id_ >= 0) {
        aural_alert_system_->unregisterAlertCallback(alert_callback_id_);
    }
    if (!active_timings_.empty() && detailed_logging_) {
        std::cerr << "Warning: " << active_timings_.size()
                  << " active timing entries at destruction" << std::endl;
    }
}

StatusCode AuralAlertTimingValidator::initialize(std::shared_ptr<AuralAlertSystem> alert_system) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!alert_system) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (initialized_) {
        return alert_system == aural_alert_system_ ? StatusCode::OK : StatusCode::ERROR_ALREADY_EXISTS;
    }
    aural_alert_system_ = std::move(alert_system);
    alert_callback_id_ = aural_alert_system_->registerAlertCallback(
        [this](const std::string& id, const std::string& event, TimePoint event_time) {
            if (event == "audible") {
                completeAlertTiming(id);
            } else if (event == "preempted") {
                failAlertTiming(id, event_time,
                                "A higher priority alert retired this request before output");
            } else if (event == "failed") {
                failAlertTiming(id, event_time,
                                "The audio backend rejected playback before output");
            } else if (event == "timing_failed") {
                failAlertTiming(id, event_time,
                                "No confirmed audio output arrived before the deadline");
            } else if (event == "retired") {
                failAlertTiming(id, event_time,
                                "No confirmed audio output arrived before retirement");
            } else if (event == "cancelled") {
                cancelAlertTiming(id);
            }
        });

    initialized_ = true;
    return StatusCode::OK;
}

StatusCode AuralAlertTimingValidator::startAlertTiming(const std::string& alert_id,
                                                       AutopilotMode mode,
                                                       AuralAlertPriority priority,
                                                       std::shared_ptr<AnnunciationDelivery> delivery) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (alert_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (active_timings_.count(alert_id) != 0) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }

    // Create timing entry
    AlertTimingEntry entry;
    entry.alert_id = alert_id;
    entry.mode = mode;
    entry.priority = priority;
    entry.start_time = delivery ? delivery->transitionTime()
                                : std::chrono::steady_clock::now();
    entry.end_time = std::chrono::steady_clock::time_point();
    entry.delivery = std::move(delivery);

    active_timings_[alert_id] = entry;

    if (detailed_logging_) {
        std::cout << "[AURAL TIMING] Started timing for alert: " << alert_id
                  << " Mode: " << static_cast<int>(mode)
                  << " Priority: " << static_cast<int>(priority) << std::endl;
    }

    return StatusCode::OK;
}

void AuralAlertTimingValidator::cancelAlertTiming(const std::string& id) {
    std::lock_guard<std::mutex> lock(mutex_);
    active_timings_.erase(id);
}

AuralAlertTimingResult AuralAlertTimingValidator::completeAlertTiming(const std::string& alert_id) {
    std::unique_lock<std::mutex> lock(mutex_);

    AuralAlertTimingResult result{};
    result.alert_id = alert_id;

    auto it = active_timings_.find(alert_id);
    if (it == active_timings_.end()) {
        // Alert not found in active timings
        result.compliant = false;
        result.do178c_compliant = false;
        result.violation_reason = "Alert not found in active timing entries";
        return result;
    }

    AlertTimingEntry& entry = it->second;
    if (entry.delivery) {
        const auto output_time = entry.delivery->outputTime();
        if (!output_time) {
            result.mode = entry.mode;
            result.priority = entry.priority;
            result.request_time = entry.start_time;
            result.max_allowed_latency = getMaxAllowedLatency(entry.priority);
            result.compliant = false;
            result.do178c_compliant = false;
            result.violation_reason = "No confirmed audio output was reported";
            return result;
        }
        if (*output_time < entry.start_time ||
            *output_time - entry.start_time > AnnunciationDelivery::deadline) {
            lock.unlock();
            return failAlertTiming(
                alert_id, std::chrono::steady_clock::now(),
                "Confirmed audio output arrived after the deadline");
        }
        entry.end_time = *output_time;
    } else if (entry.mode != AutopilotMode::NONE) {
        lock.unlock();
        return failAlertTiming(
            alert_id, std::chrono::steady_clock::now(),
            "Mode alert has no device receipt");
    } else {
        entry.end_time = std::chrono::steady_clock::now();
    }

    // Calculate latency
    auto latency = std::chrono::duration_cast<std::chrono::milliseconds>(
        entry.end_time - entry.start_time);

    // Get maximum allowed latency
    auto max_allowed = getMaxAllowedLatency(entry.priority);
    if (!custom_requirements_.empty()) {
        auto custom_it = custom_requirements_.find(entry.priority);
        if (custom_it != custom_requirements_.end()) {
            max_allowed = custom_it->second;
        }
    }

    // Build result
    result.mode = entry.mode;
    result.priority = entry.priority;
    result.request_time = entry.start_time;
    result.playback_time = entry.end_time;
    result.measured_latency = latency;
    result.max_allowed_latency = max_allowed;
    const auto elapsed = entry.end_time - entry.start_time;
    result.compliant = elapsed <= max_allowed;
    result.do178c_compliant = elapsed <= AnnunciationDelivery::deadline && result.compliant;

    if (!result.compliant) {
        std::ostringstream oss;
        oss << "Latency " << latency.count() << "ms exceeds maximum allowed "
            << max_allowed.count() << "ms for priority " << static_cast<int>(entry.priority);
        result.violation_reason = oss.str();
    } else if (!result.do178c_compliant) {
        result.violation_reason = "Exceeds DO-178C comprehensive 500ms requirement";
    }

    // Update metrics
    updateMetrics(result);

    // Store result
    completed_timings_.push_back(result);
    if (!result.compliant || !result.do178c_compliant) {
        timing_violations_.push_back(result);
        logTimingViolation(result);
    }

    // Remove from active timings
    active_timings_.erase(it);

    if (detailed_logging_) {
        std::cout << "[AURAL TIMING] Completed timing for alert: " << alert_id
                  << " Latency: " << latency.count() << "ms"
                  << " Compliant: " << (result.compliant ? "YES" : "NO")
                  << " DO-178C: " << (result.do178c_compliant ? "YES" : "NO") << std::endl;
    }

    return result;
}

AuralAlertTimingResult AuralAlertTimingValidator::failAlertTiming(
    const std::string& alert_id,
    TimePoint failure_time,
    const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);

    AuralAlertTimingResult result{};
    result.alert_id = alert_id;
    const auto it = active_timings_.find(alert_id);
    if (it == active_timings_.end()) {
        result.compliant = false;
        result.do178c_compliant = false;
        result.violation_reason = "Alert not found in active timing entries";
        return result;
    }

    const auto& entry = it->second;
    result.mode = entry.mode;
    result.priority = entry.priority;
    result.request_time = entry.start_time;
    if (entry.delivery) {
        entry.delivery->retire();
        result.playback_time = entry.delivery->outputTime().value_or(TimePoint{});
    }
    const auto observed_at = result.playback_time == TimePoint{} ? failure_time : result.playback_time;
    result.measured_latency = observed_at >= entry.start_time
        ? std::chrono::duration_cast<std::chrono::milliseconds>(observed_at - entry.start_time)
        : std::chrono::milliseconds(0);
    result.max_allowed_latency = getMaxAllowedLatency(entry.priority);
    const auto custom_it = custom_requirements_.find(entry.priority);
    if (custom_it != custom_requirements_.end()) {
        result.max_allowed_latency = custom_it->second;
    }
    result.compliant = false;
    result.do178c_compliant = false;
    result.violation_reason = reason;

    completed_timings_.push_back(result);
    timing_violations_.push_back(result);
    updateMetrics(result);
    logTimingViolation(result);
    active_timings_.erase(it);
    return result;
}

AuralAlertTimingResult AuralAlertTimingValidator::validateAlertTiming(const ActiveAuralAlert& alert) {
    AuralAlertTimingResult result{};
    result.alert_id = alert.alert_id;
    result.mode = alert.config.mode;
    result.priority = alert.config.priority;
    result.request_time = alert.activation_time;
    result.playback_time = alert.last_play_time;
    result.measured_latency = alert.actual_latency;
    result.max_allowed_latency = alert.config.max_latency;
    result.compliant = alert.latency_compliant;
    result.do178c_compliant = validateComprehensive500msRequirement(alert.actual_latency) &&
                             alert.latency_compliant;

    if (!result.compliant) {
        std::ostringstream oss;
        oss << "Alert latency " << alert.actual_latency.count()
            << "ms exceeds configured maximum " << alert.config.max_latency.count() << "ms";
        result.violation_reason = oss.str();
    } else if (!result.do178c_compliant) {
        result.violation_reason = "Exceeds DO-178C comprehensive 500ms requirement";
    }

    return result;
}

AuralAlertTimingMetrics AuralAlertTimingValidator::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto current_metrics = metrics_;
    current_metrics.do178c_compliance_percentage = calculateDO178CCompliance();

    return current_metrics;
}

bool AuralAlertTimingValidator::isDO178CCompliant() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return timingCompliantUnlocked();
}

bool AuralAlertTimingValidator::timingCompliantUnlocked() const {
    return active_timings_.empty() && timing_violations_.empty() &&
           metrics_.do178c_compliant_count == metrics_.total_alerts_validated &&
           metrics_.timing_compliant_count == metrics_.total_alerts_validated;
}

std::vector<AuralAlertTimingResult> AuralAlertTimingValidator::getTimingViolations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return timing_violations_;
}

std::string AuralAlertTimingValidator::generateDO178CComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(2);

    report << "=== DO-178C AURAL ALERT TIMING COMPLIANCE REPORT ===\n\n";

    report << "Executive Summary:\n";
    report << "-----------------\n";
    report << "Total Alerts Validated: " << metrics_.total_alerts_validated << "\n";
    report << "DO-178C Compliance: " << (timingCompliantUnlocked() ? "PASS" : "FAIL") << "\n";
    report << "Compliance Percentage: " << calculateDO178CCompliance() << "%\n\n";

    report << "Timing Performance:\n";
    report << "------------------\n";
    report << "Average Latency: " << metrics_.average_latency_ms << "ms\n";
    report << "Maximum Latency: " << metrics_.max_latency_ms << "ms\n";
    report << "Minimum Latency: " << metrics_.min_latency_ms << "ms\n\n";

    report << "Compliance by Priority:\n";
    report << "----------------------\n";
    for (const auto& pair : metrics_.average_latency_by_priority) {
        AuralAlertPriority priority = pair.first;
        double avg_latency = pair.second;
        size_t violations = metrics_.violation_count_by_priority.at(priority);

        report << "Priority " << static_cast<int>(priority) << ": ";
        report << "Avg=" << avg_latency << "ms, ";
        report << "Violations=" << violations << ", ";
        report << "Max Allowed=" << getMaxAllowedLatency(priority).count() << "ms\n";
    }
    report << "\n";

    report << "DO-178C Requirements Validation:\n";
    report << "-------------------------------\n";
    report << "Section 2.2 - Mode annunciations within 0.5s: ";
    report << (metrics_.comprehensive_500ms_violations == 0 ? "PASS" : "FAIL");
    report << " (" << metrics_.comprehensive_500ms_violations << " violations)\n";

    report << "Section 2.2 - Critical alerts within 100ms: ";
    report << (metrics_.critical_violations == 0 ? "PASS" : "FAIL");
    report << " (" << metrics_.critical_violations << " violations)\n";

    report << "Section 2.2 - Warning alerts within 200ms: ";
    report << (metrics_.warning_violations == 0 ? "PASS" : "FAIL");
    report << " (" << metrics_.warning_violations << " violations)\n\n";

    if (!timing_violations_.empty()) {
        report << "Timing Violations Detail:\n";
        report << "------------------------\n";
        for (const auto& violation : timing_violations_) {
            report << "Alert: " << violation.alert_id << "\n";
            report << "  Mode: " << static_cast<int>(violation.mode) << "\n";
            report << "  Priority: " << static_cast<int>(violation.priority) << "\n";
            report << "  Latency: " << violation.measured_latency.count() << "ms\n";
            report << "  Max Allowed: " << violation.max_allowed_latency.count() << "ms\n";
            report << "  Reason: " << violation.violation_reason << "\n\n";
        }
    }

    report << "Certification Status:\n";
    report << "-------------------\n";
    if (timingCompliantUnlocked()) {
        report << "System meets all DO-178C timing requirements for aural alerts.\n";
        report << "Certification evidence package can be generated.\n";
    } else {
        report << "System does NOT meet DO-178C timing requirements.\n";
        report << "Corrective actions required before certification.\n";
    }

    report << "\n=== END OF REPORT ===\n";

    return report.str();
}

void AuralAlertTimingValidator::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    active_timings_.clear();
    completed_timings_.clear();
    timing_violations_.clear();

    // Reset metrics
    metrics_ = AuralAlertTimingMetrics();
    metrics_.do178c_compliance_percentage = 100.0;
}

StatusCode AuralAlertTimingValidator::setCustomTimingRequirement(AuralAlertPriority priority,
                                                                 std::chrono::milliseconds max_latency) {
    std::lock_guard<std::mutex> lock(mutex_);

    custom_requirements_[priority] = max_latency;

    return StatusCode::OK;
}

void AuralAlertTimingValidator::setDetailedLogging(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    detailed_logging_ = enabled;
}

StatusCode AuralAlertTimingValidator::exportTimingData(const std::string& filepath) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ofstream file(filepath);
    if (!file.is_open()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    // Write CSV header
    file << "timestamp,alert_id,mode,priority,latency_ms,max_allowed_ms,"
         << "compliant,do178c_compliant,violation_reason\n";

    // Write timing data
    for (const auto& result : completed_timings_) {
        auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
            result.request_time.time_since_epoch()).count();

        file << timestamp << ",";
        file << result.alert_id << ",";
        file << static_cast<int>(result.mode) << ",";
        file << static_cast<int>(result.priority) << ",";
        file << result.measured_latency.count() << ",";
        file << result.max_allowed_latency.count() << ",";
        file << (result.compliant ? "1" : "0") << ",";
        file << (result.do178c_compliant ? "1" : "0") << ",";
        file << "\"" << result.violation_reason << "\"\n";
    }

    file.close();
    return StatusCode::OK;
}

bool AuralAlertTimingValidator::validateComprehensive500msRequirement(std::chrono::milliseconds latency) {
    return latency.count() <= 500;
}

std::chrono::milliseconds AuralAlertTimingValidator::getMaxAllowedLatency(AuralAlertPriority priority) {
    switch (priority) {
        case AuralAlertPriority::CRITICAL:
            return std::chrono::milliseconds(100);  // DO-178C: 100ms for critical
        case AuralAlertPriority::WARNING:
            return std::chrono::milliseconds(200);  // DO-178C: implied for warnings
        case AuralAlertPriority::CAUTION:
            return std::chrono::milliseconds(300);  // Conservative for caution
        case AuralAlertPriority::ADVISORY:
            return std::chrono::milliseconds(400);  // Conservative for advisory
        case AuralAlertPriority::STATUS:
            return std::chrono::milliseconds(500);  // DO-178C: 500ms comprehensive
        default:
            return std::chrono::milliseconds(500);
    }
}

void AuralAlertTimingValidator::updateMetrics(const AuralAlertTimingResult& result) {
    // Note: Called with lock held

    metrics_.total_alerts_validated++;

    if (result.compliant) {
        metrics_.timing_compliant_count++;
    }

    if (result.do178c_compliant) {
        metrics_.do178c_compliant_count++;
    }

    double latency_ms = result.measured_latency.count();

    // Update min/max/average
    if (metrics_.min_latency_ms == 0.0 || latency_ms < metrics_.min_latency_ms) {
        metrics_.min_latency_ms = latency_ms;
    }
    if (latency_ms > metrics_.max_latency_ms) {
        metrics_.max_latency_ms = latency_ms;
    }

    // Update running average
    double n = static_cast<double>(metrics_.total_alerts_validated);
    metrics_.average_latency_ms = ((metrics_.average_latency_ms * (n - 1)) + latency_ms) / n;

    // Update priority-specific metrics
    if (metrics_.average_latency_by_priority.find(result.priority) ==
        metrics_.average_latency_by_priority.end()) {
        metrics_.average_latency_by_priority[result.priority] = latency_ms;
        metrics_.violation_count_by_priority[result.priority] = 0;
    } else {
        // Update running average for this priority
        // (This is simplified - in production would track count per priority)
        double current_avg = metrics_.average_latency_by_priority[result.priority];
        metrics_.average_latency_by_priority[result.priority] =
            (current_avg + latency_ms) / 2.0;
    }

    // Update mode-specific metrics
    if (metrics_.average_latency_by_mode.find(result.mode) ==
        metrics_.average_latency_by_mode.end()) {
        metrics_.average_latency_by_mode[result.mode] = latency_ms;
        metrics_.violation_count_by_mode[result.mode] = 0;
    } else {
        double current_avg = metrics_.average_latency_by_mode[result.mode];
        metrics_.average_latency_by_mode[result.mode] =
            (current_avg + latency_ms) / 2.0;
    }

    // Track violations
    if (!result.compliant) {
        metrics_.violation_count_by_priority[result.priority]++;
        metrics_.violation_count_by_mode[result.mode]++;

        if (result.priority == AuralAlertPriority::CRITICAL) {
            metrics_.critical_violations++;
        } else if (result.priority == AuralAlertPriority::WARNING) {
            metrics_.warning_violations++;
        }
    }

    if (result.playback_time == TimePoint{} ||
        result.playback_time - result.request_time > AnnunciationDelivery::deadline) {
        metrics_.comprehensive_500ms_violations++;
    }
}

void AuralAlertTimingValidator::logTimingViolation(const AuralAlertTimingResult& result) {
    // Note: Called with lock held

    std::cerr << "[AURAL TIMING VIOLATION]\n";
    std::cerr << "  Alert ID: " << result.alert_id << "\n";
    std::cerr << "  Mode: " << static_cast<int>(result.mode) << "\n";
    std::cerr << "  Priority: " << static_cast<int>(result.priority) << "\n";
    std::cerr << "  Measured Latency: " << result.measured_latency.count() << "ms\n";
    std::cerr << "  Max Allowed: " << result.max_allowed_latency.count() << "ms\n";
    std::cerr << "  DO-178C Compliant: " << (result.do178c_compliant ? "NO" : "NO") << "\n";
    std::cerr << "  Reason: " << result.violation_reason << "\n";
    std::cerr << std::endl;
}

double AuralAlertTimingValidator::calculateDO178CCompliance() const {
    // Note: Called with lock held

    if (metrics_.total_alerts_validated == 0) {
        return 100.0;
    }

    return (static_cast<double>(metrics_.do178c_compliant_count) /
            static_cast<double>(metrics_.total_alerts_validated)) * 100.0;
}

std::unique_ptr<AuralAlertTimingValidator> createAuralAlertTimingValidator() {
    return std::make_unique<AuralAlertTimingValidator>();
}

} // namespace ap
