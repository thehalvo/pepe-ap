#ifndef REAL_TIME_MONITORING_H
#define REAL_TIME_MONITORING_H

#include <chrono>
#include <functional>
#include <string>
#include <map>
#include <atomic>

namespace ap {
namespace monitoring {

struct TimingViolation {
    std::string component_name;
    std::chrono::microseconds expected_duration;
    std::chrono::microseconds actual_duration;
    std::chrono::steady_clock::time_point timestamp;
};

struct JitterMetrics {
    std::chrono::microseconds min_period;
    std::chrono::microseconds max_period;
    std::chrono::microseconds avg_period;
    double jitter_percent = 0.0;
    uint64_t sample_count = 0;
};

class RealTimeMonitor {
public:
    RealTimeMonitor() = default;
    virtual ~RealTimeMonitor() = default;

    virtual void startTiming(const std::string& component) {}
    virtual void stopTiming(const std::string& component) {}

    virtual std::chrono::microseconds getLastDuration(const std::string& component) const {
        return std::chrono::microseconds(0);
    }

    virtual JitterMetrics getJitterMetrics(const std::string& component) const {
        return JitterMetrics{};
    }

    virtual bool hasViolation(const std::string& component) const { return false; }

    using ViolationCallback = std::function<void(const TimingViolation&)>;
    virtual void setViolationCallback(ViolationCallback callback) {}
};

} // namespace monitoring
} // namespace ap

#endif // REAL_TIME_MONITORING_H
