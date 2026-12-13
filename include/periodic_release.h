#pragma once

#include <chrono>
#include <thread>

namespace ap {

inline void waitForPeriodicRelease(std::chrono::steady_clock::time_point release) {
#if defined(__APPLE__)
    // The host can coalesce a 20 ms sleep by up to half its duration. Shorten
    // the final sleep while retaining the absolute deadline and yielding the CPU.
    for (;;) {
        const auto remaining = release - std::chrono::steady_clock::now();
        if (remaining <= std::chrono::milliseconds(2)) break;
        std::this_thread::sleep_for(remaining - remaining / 3);
    }
#endif
    std::this_thread::sleep_until(release);
}

} // namespace ap
