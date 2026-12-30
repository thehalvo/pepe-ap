#pragma once

#include "arinc_429_interface.h"
#include "hal/arinc_hal_interface.h"

namespace avionics::arinc429_detail {

inline bool isValidRxTimestamp(
    std::chrono::steady_clock::time_point timestamp,
    autopilot::hal::RxTimestampQuality quality,
    bool synchronized_rx_timestamps,
    std::chrono::steady_clock::time_point reference_time) noexcept {
    using autopilot::hal::RxTimestampQuality;
    return timestamp > std::chrono::steady_clock::time_point{} &&
           timestamp <= reference_time &&
           (quality == RxTimestampQuality::HARDWARE_CAPTURE ||
            (!synchronized_rx_timestamps && quality == RxTimestampQuality::CONSERVATIVE_FIFO_BOUND));
}

inline autopilot::hal::HALResult readTimestampedWord(
    autopilot::hal::ARINC429HAL& hardware,
    ARINC429Word& word,
    bool synchronized_rx_timestamps) {
    uint32_t raw_word = 0;
    auto timestamp = std::chrono::steady_clock::time_point{};
    auto quality = autopilot::hal::RxTimestampQuality::UNAVAILABLE;

    const auto result = hardware.read_timestamped_word(raw_word, timestamp, quality);
    if (result != autopilot::hal::HALResult::SUCCESS) {
        return result;
    }

    if (!isValidRxTimestamp(timestamp, quality, synchronized_rx_timestamps,
                            std::chrono::steady_clock::now())) {
        return autopilot::hal::HALResult::TIMING_ERROR;
    }

    word.raw_word = raw_word;
    word.timestamp = timestamp;
    return autopilot::hal::HALResult::SUCCESS;
}

}
