#include "fcc_board_processor.h"

#include <chrono>
#include <cmath>

namespace ap {
namespace {

constexpr auto kMaximumBoardHealthAge = std::chrono::milliseconds(100);

}

std::optional<double> readFCCBoardUtilization(
    const FCCBoardProcessorPort& port, int channel_id, uint32_t device_id,
    bool require_memory_protection) noexcept {
    if (channel_id < 0 || device_id == 0) return std::nullopt;

    FCCBoardHealthSample sample;
    if (!port.readHealth(sample) || sample.channel_id != channel_id ||
        sample.device_id != device_id || sample.sampled_at == TimePoint{} ||
        sample.sampled_at == TimePoint::min() ||
        !sample.hardware_healthy ||
        (require_memory_protection && !sample.memory_protected) ||
        sample.total_ticks == 0 || sample.busy_ticks > sample.total_ticks) {
        return std::nullopt;
    }

    const auto now = std::chrono::steady_clock::now();
    if (sample.sampled_at > now ||
        sample.sampled_at <= now - kMaximumBoardHealthAge) {
        return std::nullopt;
    }

    const long double utilization =
        100.0L * static_cast<long double>(sample.busy_ticks) /
        static_cast<long double>(sample.total_ticks);
    const double result = static_cast<double>(utilization);
    if (!std::isfinite(result) || result < 0.0 || result > 100.0) return std::nullopt;
    return result;
}

}
