#ifndef FAULT_DETECTION_TIMING_MONITOR_H
#define FAULT_DETECTION_TIMING_MONITOR_H

#include "ap_types.h"
#include <unordered_map>
#include <chrono>
#include <atomic>
#include <mutex>
#include <deque>
#include <string>

namespace ap {

/**
 * @brief Timing metrics for fault detection performance monitoring
 */
struct FaultDetectionTimingMetrics {
    Milliseconds last_detection_time_ms = 0.0;
    Milliseconds max_detection_time_ms = 0.0;
    Milliseconds min_detection_time_ms = 1000.0;
    Milliseconds avg_detection_time_ms = 0.0;
    int total_detections = 0;
    int timing_violations = 0;
    double violation_rate = 0.0;
    std::chrono::steady_clock::time_point last_violation_time;
};

/**
 * @brief Monitors fault detection timing to ensure 100ms requirement compliance
 * 
 * DAL: A (critical for safety requirement compliance)
 */
class FaultDetectionTimingMonitor {
public:
    static constexpr Milliseconds MAX_FAULT_DETECTION_TIME_MS = 100.0;
    static constexpr int TIMING_HISTORY_SIZE = 100;
    
    FaultDetectionTimingMonitor();
    ~FaultDetectionTimingMonitor() = default;
    
    /**
     * @brief Start timing a fault detection sequence
     * @return Handle to identify this timing sequence
     */
    uint64_t startTiming();
    
    /**
     * @brief End timing a fault detection sequence
     * @param handle Timing handle from startTiming()
     * @return Detection time in milliseconds
     */
    Milliseconds endTiming(uint64_t handle);
    
    /**
     * @brief Check if last detection met timing requirement
     * @return true if within 100ms, false otherwise
     */
    bool isTimingRequirementMet() const;
    
    /**
     * @brief Get current timing metrics
     * @return Current timing metrics
     */
    FaultDetectionTimingMetrics getMetrics() const;
    
    /**
     * @brief Get timing history for analysis
     * @return Recent timing measurements
     */
    std::deque<Milliseconds> getTimingHistory() const;
    
    /**
     * @brief Check if system is consistently meeting timing requirements
     * @param threshold Maximum allowed violation rate (0.0-1.0)
     * @return true if violation rate is below threshold
     */
    bool isTimingHealthy(double threshold = 0.05) const;
    
    /**
     * @brief Generate timing report for logging
     * @return Formatted timing report string
     */
    std::string generateTimingReport() const;
    
    /**
     * @brief Reset timing statistics
     */
    void reset();

private:
    /**
     * @brief Update timing statistics with new measurement
     * @param detection_time_ms New detection time measurement
     */
    void updateStatistics(Milliseconds detection_time_ms);
    
    // Active timing sequences
    std::unordered_map<uint64_t, std::chrono::steady_clock::time_point> active_timings_;
    
    // Timing metrics
    FaultDetectionTimingMetrics metrics_;
    
    // Timing history for analysis
    std::deque<Milliseconds> timing_history_;
    
    // Handle counter
    std::atomic<uint64_t> next_handle_{1};
    
    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // FAULT_DETECTION_TIMING_MONITOR_H