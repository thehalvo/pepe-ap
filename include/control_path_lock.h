#pragma once

#include <algorithm>
#include <chrono>
#include <mutex>

namespace ap {

// A short reader may overlap a control release. Limit each acquisition to
// 0.5 percent of a 20 ms frame and never extend the caller's earlier deadline.
inline std::unique_lock<std::mutex> lockForControl(
    std::mutex& mutex, std::chrono::steady_clock::time_point deadline) {
    using Clock = std::chrono::steady_clock;
    std::unique_lock<std::mutex> lock(mutex, std::defer_lock);
    if (Clock::now() >= deadline) return lock;
    // A preemption surrounding an uncontended acquisition consumes the
    // caller's budget, but does not indicate contention with another owner.
    if (lock.try_lock()) {
        if (Clock::now() >= deadline) lock.unlock();
        return lock;
    }
    const auto start = Clock::now();
    const auto limit = std::min(deadline, start + std::chrono::microseconds(100));
    if (start >= limit) return lock;
    for (unsigned attempt = 0; attempt < 4096; ++attempt) {
        if (lock.try_lock()) {
            if (Clock::now() >= limit) lock.unlock();
            break;
        }
        if (Clock::now() >= limit) break;
    }
    return lock;
}

// Calls outside a release can wait for initialization and diagnostics.
inline std::unique_lock<std::mutex> lockWithDeadline(
    std::mutex& mutex, std::chrono::steady_clock::time_point deadline) {
    return deadline == std::chrono::steady_clock::time_point::max()
        ? std::unique_lock<std::mutex>(mutex) : lockForControl(mutex, deadline);
}

}
