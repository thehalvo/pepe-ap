#include "fault_detection_timing_monitor.h"
#include "logger.h"
#include <sstream>
#include <iomanip>
#include <numeric>

namespace ap {

FaultDetectionTimingMonitor::FaultDetectionTimingMonitor() {
    metrics_.last_violation_time = std::chrono::steady_clock::time_point::min();
}

uint64_t FaultDetectionTimingMonitor::startTiming() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    uint64_t handle = next_handle_++;
    active_timings_[handle] = std::chrono::steady_clock::now();
    
    return handle;
}

Milliseconds FaultDetectionTimingMonitor::endTiming(uint64_t handle) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = active_timings_.find(handle);
    if (it == active_timings_.end()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Invalid timing handle: " + std::to_string(handle));
        return -1.0;
    }
    
    auto start_time = it->second;
    auto end_time = std::chrono::steady_clock::now();
    active_timings_.erase(it);
    
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time).count() / 1000.0;
    
    updateStatistics(duration);
    
    return duration;
}

void FaultDetectionTimingMonitor::updateStatistics(Milliseconds detection_time_ms) {
    metrics_.last_detection_time_ms = detection_time_ms;
    metrics_.total_detections++;
    
    // Update min/max
    metrics_.max_detection_time_ms = std::max(metrics_.max_detection_time_ms, detection_time_ms);
    metrics_.min_detection_time_ms = std::min(metrics_.min_detection_time_ms, detection_time_ms);
    
    // Check for timing violation
    if (detection_time_ms > MAX_FAULT_DETECTION_TIME_MS) {
        metrics_.timing_violations++;
        metrics_.last_violation_time = std::chrono::steady_clock::now();
        
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Fault detection timing violation: " + 
                      std::to_string(detection_time_ms) + "ms (max: " +
                      std::to_string(MAX_FAULT_DETECTION_TIME_MS) + "ms)");
    }
    
    // Update violation rate
    if (metrics_.total_detections > 0) {
        metrics_.violation_rate = static_cast<double>(metrics_.timing_violations) / 
                                 metrics_.total_detections;
    }
    
    // Add to timing history
    timing_history_.push_back(detection_time_ms);
    if (timing_history_.size() > TIMING_HISTORY_SIZE) {
        timing_history_.pop_front();
    }
    
    // Update average (using only recent history)
    if (!timing_history_.empty()) {
        double sum = std::accumulate(timing_history_.begin(), timing_history_.end(), 0.0);
        metrics_.avg_detection_time_ms = sum / timing_history_.size();
    }
}

bool FaultDetectionTimingMonitor::isTimingRequirementMet() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_.last_detection_time_ms <= MAX_FAULT_DETECTION_TIME_MS;
}

FaultDetectionTimingMetrics FaultDetectionTimingMonitor::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

std::deque<Milliseconds> FaultDetectionTimingMonitor::getTimingHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return timing_history_;
}

bool FaultDetectionTimingMonitor::isTimingHealthy(double threshold) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Need sufficient samples
    if (metrics_.total_detections < 10) {
        return true;  // Not enough data yet
    }
    
    return metrics_.violation_rate <= threshold;
}

std::string FaultDetectionTimingMonitor::generateTimingReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::ostringstream report;
    report << std::fixed << std::setprecision(2);
    report << "=== Fault Detection Timing Report ===" << std::endl;
    report << "Total detections: " << metrics_.total_detections << std::endl;
    report << "Timing violations: " << metrics_.timing_violations << std::endl;
    report << "Violation rate: " << (metrics_.violation_rate * 100.0) << "%" << std::endl;
    report << "Last detection time: " << metrics_.last_detection_time_ms << "ms" << std::endl;
    report << "Average detection time: " << metrics_.avg_detection_time_ms << "ms" << std::endl;
    report << "Min detection time: " << metrics_.min_detection_time_ms << "ms" << std::endl;
    report << "Max detection time: " << metrics_.max_detection_time_ms << "ms" << std::endl;
    
    if (metrics_.timing_violations > 0) {
        auto time_since_violation = std::chrono::steady_clock::now() - metrics_.last_violation_time;
        auto seconds = std::chrono::duration_cast<std::chrono::seconds>(time_since_violation).count();
        report << "Time since last violation: " << seconds << "s" << std::endl;
    }
    
    // Timing distribution
    if (!timing_history_.empty()) {
        int under_50ms = 0, under_75ms = 0, under_100ms = 0, over_100ms = 0;
        for (const auto& time : timing_history_) {
            if (time <= 50.0) under_50ms++;
            else if (time <= 75.0) under_75ms++;
            else if (time <= 100.0) under_100ms++;
            else over_100ms++;
        }
        
        report << std::endl << "Timing distribution (last " << timing_history_.size() << " samples):" << std::endl;
        report << "  0-50ms: " << under_50ms << " (" << (under_50ms * 100.0 / timing_history_.size()) << "%)" << std::endl;
        report << "  50-75ms: " << under_75ms << " (" << (under_75ms * 100.0 / timing_history_.size()) << "%)" << std::endl;
        report << "  75-100ms: " << under_100ms << " (" << (under_100ms * 100.0 / timing_history_.size()) << "%)" << std::endl;
        report << "  >100ms: " << over_100ms << " (" << (over_100ms * 100.0 / timing_history_.size()) << "%)" << std::endl;
    }
    
    report << "===================================" << std::endl;
    
    return report.str();
}

void FaultDetectionTimingMonitor::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    active_timings_.clear();
    timing_history_.clear();
    
    metrics_ = FaultDetectionTimingMetrics();
    metrics_.last_violation_time = std::chrono::steady_clock::time_point::min();
}

} // namespace ap