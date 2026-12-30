#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

namespace autopilot::hal::arinc429_detail {

// A synchronized board exposes the low 32 bits of steady clock microseconds.
// Only accept a capture inside the interval since the FIFO was known empty.
inline std::optional<std::chrono::steady_clock::time_point> expand_rx_timestamp(
    uint32_t captured_us,
    std::chrono::steady_clock::time_point empty_at,
    std::chrono::steady_clock::time_point observed_at) noexcept {
    using Clock = std::chrono::steady_clock;
    using std::chrono::duration_cast;
    using std::chrono::microseconds;

    if (empty_at <= Clock::time_point{} || observed_at < empty_at) return std::nullopt;
    const auto earliest = duration_cast<microseconds>(empty_at.time_since_epoch());
    const auto latest = duration_cast<microseconds>(observed_at.time_since_epoch());
    const auto window = latest - earliest;
    if (window >= microseconds{1LL << 31}) return std::nullopt;

    // Unsigned subtraction preserves the elapsed time across counter wrap.
    const uint32_t elapsed_us = static_cast<uint32_t>(latest.count()) - captured_us;
    const auto age = microseconds{elapsed_us};
    if (age > window || age >= latest) return std::nullopt;
    return Clock::time_point{duration_cast<Clock::duration>(latest - age)};
}

}
