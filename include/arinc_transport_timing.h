#pragma once

#include <algorithm>
#include <chrono>
#include <cstddef>

namespace avionics::transport_timing {

using Clock = std::chrono::steady_clock;

// The two sensor buses run in parallel at 100 kbit/s. Each word occupies
// 32 bits followed by a four bit gap before the next transmission.
inline constexpr std::size_t sensor_frame_words = 22;
inline constexpr auto sensor_frame_transfer =
    std::chrono::microseconds{10} * (32 + 4) * sensor_frame_words;

inline constexpr bool isLatencyWithinBudget(Clock::duration latency,
                                            Clock::duration budget) noexcept {
    return latency >= Clock::duration::zero() && latency <= budget;
}

// The sensor pipeline must finish strictly before 50 ms. A shorter driver
// timeout is inclusive and applies to both queueing and transmission.
inline constexpr bool meetsTransportDeadline(
    Clock::duration latency, std::chrono::milliseconds timeout) noexcept {
    constexpr std::chrono::milliseconds limit{50};
    return latency < limit && isLatencyWithinBudget(latency, std::min(timeout, limit));
}

template <typename Metrics>
bool recordLatency(Metrics& metrics, Clock::duration latency,
                   std::chrono::milliseconds timeout, bool completed) noexcept {
    const auto us = std::chrono::duration_cast<std::chrono::microseconds>(latency).count();
    auto maximum = metrics.max_transport_latency_us.load();
    while (us > maximum && !metrics.max_transport_latency_us.compare_exchange_weak(maximum, us)) {
    }
    const bool compliant = completed && meetsTransportDeadline(latency, timeout);
    if (!compliant) metrics.timing_violations.fetch_add(1);
    return compliant;
}

// Called under the handler lock. Readers, including callbacks, can check
// the deadline without acquiring the lock or waiting for the monitor.
template <typename Handlers>
Clock::time_point firstExpiry(const Handlers& handlers) noexcept {
    auto deadline = Clock::time_point::max();
    for (const auto& entry : handlers) {
        const auto& handler = entry.second;
        if (!handler.is_critical || handler.last_received == Clock::time_point{}) continue;
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            Clock::time_point::max() - handler.last_received);
        if (handler.max_age <= remaining) {
            deadline = std::min(deadline, handler.last_received + handler.max_age);
        }
    }
    return deadline;
}

}
