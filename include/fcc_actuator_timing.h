#pragma once

#include <algorithm>
#include <chrono>

namespace ap::fcc_actuator_timing {

using TimePoint = std::chrono::steady_clock::time_point;

inline constexpr auto sensor_processing = std::chrono::milliseconds(5);
inline constexpr auto health_check = std::chrono::milliseconds(2);
inline constexpr auto command_generation = std::chrono::milliseconds(8);
inline constexpr auto timing_validation = std::chrono::milliseconds(1);
inline constexpr auto channel_exchange = std::chrono::milliseconds(2);

// Bound the whole release before navigation can block. Preserve time for
// validation even when the watchdog expires before the cycle deadline.
constexpr TimePoint initialDeadline(TimePoint release, TimePoint expires) noexcept {
    if (expires <= release + timing_validation) return release;
    return std::min(release + sensor_processing + health_check + command_generation,
                    expires - timing_validation);
}

// The control law gets its own allocation and cannot extend the release.
constexpr TimePoint controlDeadline(TimePoint initial, TimePoint control_start) noexcept {
    return std::min(initial, control_start + command_generation);
}

constexpr TimePoint exchangeDeadline(TimePoint control_deadline, TimePoint start) noexcept {
    return std::min(control_deadline, start + channel_exchange);
}

}
