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
inline constexpr auto processor_execution =
    command_generation - channel_exchange - timing_validation;

namespace detail {

constexpr TimePoint boundedDeadline(TimePoint start, std::chrono::milliseconds budget) noexcept {
    const auto duration = std::chrono::duration_cast<TimePoint::duration>(budget);
    if (start > TimePoint::max() - duration) return TimePoint::max();
    return start + duration;
}

constexpr TimePoint deadlineBeforeReserve(TimePoint deadline, TimePoint start,
                                          std::chrono::milliseconds reserve) noexcept {
    const auto reserve_deadline = boundedDeadline(start, reserve);
    if (deadline <= reserve_deadline) return start;
    return deadline - std::chrono::duration_cast<TimePoint::duration>(reserve);
}

}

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

// Give parallel processors one shared deadline inside the command allocation.
constexpr TimePoint processorDeadline(TimePoint control_deadline, TimePoint start) noexcept {
    return std::min(detail::boundedDeadline(start, processor_execution),
                    detail::deadlineBeforeReserve(
                        control_deadline, start, channel_exchange + timing_validation));
}

// Bound board transport while preserving the exchange allocation.
constexpr TimePoint boardDeadline(TimePoint control_deadline, TimePoint start) noexcept {
    return std::min(detail::boundedDeadline(start, std::chrono::milliseconds(3)),
                    detail::deadlineBeforeReserve(control_deadline, start, channel_exchange));
}

}
